-- Deterministic Phase-1 Auto-Tuner for ArduSub (ALT_HOLD / CONST_POS_MODE)
-- Tunes Roll, Pitch (skipped on 6-thruster FRAME_CONFIG == 1), Yaw, and Depth (D)
-- using bounded relay feedback (rotational) and step excitation (vertical).

local MAV_SEVERITY_INFO = 6
local MAV_SEVERITY_WARNING = 4

local PARAM_TABLE_KEY = 97
local PARAM_TABLE_PREFIX = "SATU_"

local ALT_HOLD_MODE = 2
local UPDATE_HZ = 50
local DT_MS = 1000 / UPDATE_HZ
local GRAVITY_MSS = 9.80665

assert(param:add_table(PARAM_TABLE_KEY, PARAM_TABLE_PREFIX, 6), "SATU: could not add param table")

-- @Param: SATU_ENABLE
-- @DisplayName: Sub AutoTune enable
-- @Description: Enable ArduSub Lua autotuner
-- @Values: 0:Disabled,1:Enabled
-- @User: Standard
assert(param:add_param(PARAM_TABLE_KEY, 1, "ENABLE", 0), "SATU: add ENABLE failed")

-- @Param: SATU_CMD
-- @DisplayName: Sub AutoTune command
-- @Description: 0:Idle, 1:Start tune, 2:Save tuned params, 3:Restore original params
-- @Values: 0:Idle,1:Start,2:Save,3:Restore
-- @User: Standard
assert(param:add_param(PARAM_TABLE_KEY, 2, "CMD", 0), "SATU: add CMD failed")

-- @Param: SATU_AXES
-- @DisplayName: Sub AutoTune axes bitmask
-- @Description: Bitmask of axes to tune (Pitch automatically skipped on 6-thruster FRAME_CONFIG=1)
-- @Bitmask: 0:Roll,1:Pitch,2:Yaw,3:Depth
-- @User: Standard
assert(param:add_param(PARAM_TABLE_KEY, 3, "AXES", 15), "SATU: add AXES failed")

-- @Param: SATU_AMP_ATT
-- @DisplayName: Sub AutoTune rotational relay amplitude
-- @Description: Normalized actuator relay amplitude for Roll/Pitch/Yaw identification
-- @Range: 0.05 0.6
-- @User: Standard
assert(param:add_param(PARAM_TABLE_KEY, 4, "AMP_ATT", 0.25), "SATU: add AMP_ATT failed")

-- @Param: SATU_AMP_D
-- @DisplayName: Sub AutoTune depth step amplitude
-- @Description: Vertical depth step offset in meters for Depth loop identification
-- @Range: 0.1 1.5
-- @Units: m
-- @User: Standard
assert(param:add_param(PARAM_TABLE_KEY, 5, "AMP_D", 0.30), "SATU: add AMP_D failed")

-- @Param: SATU_ANG_MAX
-- @DisplayName: Sub AutoTune max attitude error
-- @Description: Abort and restore original parameters if attitude error exceeds this angle
-- @Range: 10 80
-- @Units: deg
-- @User: Standard
assert(param:add_param(PARAM_TABLE_KEY, 6, "ANG_MAX", 35.0), "SATU: add ANG_MAX failed")

local SATU_ENABLE  = Parameter("SATU_ENABLE")
local SATU_CMD     = Parameter("SATU_CMD")
local SATU_AXES    = Parameter("SATU_AXES")
local SATU_AMP_ATT = Parameter("SATU_AMP_ATT")
local SATU_AMP_D   = Parameter("SATU_AMP_D")
local SATU_ANG_MAX = Parameter("SATU_ANG_MAX")

local TUNED_PARAM_NAMES = {
    "ATC_RAT_RLL_P", "ATC_RAT_RLL_I", "ATC_RAT_RLL_D", "ATC_ANG_RLL_P",
    "ATC_RAT_PIT_P", "ATC_RAT_PIT_I", "ATC_RAT_PIT_D", "ATC_ANG_PIT_P",
    "ATC_RAT_YAW_P", "ATC_RAT_YAW_I", "ATC_RAT_YAW_D", "ATC_ANG_YAW_P",
    "PSC_D_ACC_P", "PSC_D_ACC_I", "PSC_D_VEL_P", "PSC_D_VEL_I", "PSC_D_POS_P",
}

local SAFE_BASELINE = {
    ATC_RAT_RLL_P = 0.135, ATC_RAT_RLL_I = 0.090, ATC_RAT_RLL_D = 0.0036, ATC_ANG_RLL_P = 6.0,
    ATC_RAT_PIT_P = 0.135, ATC_RAT_PIT_I = 0.090, ATC_RAT_PIT_D = 0.0036, ATC_ANG_PIT_P = 6.0,
    ATC_RAT_YAW_P = 0.180, ATC_RAT_YAW_I = 0.018, ATC_RAT_YAW_D = 0.0,    ATC_ANG_YAW_P = 6.0,
    PSC_D_ACC_P = 0.05, PSC_D_ACC_I = 0.01, PSC_D_VEL_P = 6.0, PSC_D_VEL_I = 0.0, PSC_D_POS_P = 2.5,
}

local AXIS_LIST = {
    { name = "RLL", bit = 1, id = 1, kind = "rot", idx = 1 },
    { name = "PIT", bit = 2, id = 2, kind = "rot", idx = 2 },
    { name = "YAW", bit = 4, id = 3, kind = "rot", idx = 3 },
    { name = "D",   bit = 8, id = 4, kind = "dep", idx = 4 },
}

-- Pre-allocated vectors to avoid inner-loop allocations
local ZERO_VEC = Vector3f()
local CMD_VEC = Vector3f()
local POS_OFF_VEC = Vector3f()

local p_handles = {}
local saved_vals = {}
local tuned_vals = {}
local has_backup = false
local last_cmd = 0

-- Runtime state machine
local state = "IDLE" -- IDLE, ROT_RELAY, ROT_SETTLE, DEP_BASE, DEP_STEP, DONE
local axis_queue = {}
local queue_pos = 1
local state_start_ms = 0

-- Rotational relay state
local relay_sign = 1
local relay_theta0 = 0.0
local relay_switch_ms = 0
local relay_peak_rate = 0.0
local relay_half_periods = {}
local relay_peak_rates = {}

-- Depth step state
local dep_thr0 = 0.5
local dep_acc0 = 0.0
local dep_thr0_sum = 0.0
local dep_acc0_sum = 0.0
local dep_base_cnt = 0
local dep_dacc_sum = 0.0
local dep_dthr_sum = 0.0
local dep_max_srate = 0.0

local function now_ms()
    return millis():tofloat()
end

local function clamp(val, lo, hi)
    if val < lo then
        return lo
    end
    if val > hi then
        return hi
    end
    return val
end

local function wrap_pi(angle_rad)
    while angle_rad > math.pi do
        angle_rad = angle_rad - 2.0 * math.pi
    end
    while angle_rad < -math.pi do
        angle_rad = angle_rad + 2.0 * math.pi
    end
    return angle_rad
end

local function bind_params()
    for _, name in ipairs(TUNED_PARAM_NAMES) do
        local p = Parameter()
        if p:init(name) then
            p_handles[name] = p
        end
    end
end

local function clear_excitations()
    AC_AttitudeControl:set_sysid_actuator(ZERO_VEC)
    POS_OFF_VEC:x(0)
    POS_OFF_VEC:y(0)
    POS_OFF_VEC:z(0)
    poscontrol:set_posvelaccel_offset(POS_OFF_VEC, ZERO_VEC, ZERO_VEC)
end

local function snapshot_params()
    saved_vals = {}
    for _, name in ipairs(TUNED_PARAM_NAMES) do
        if p_handles[name] then
            saved_vals[name] = p_handles[name]:get()
        end
    end
    has_backup = true
end

local function apply_safe_baseline(axes_mask)
    for _, name in ipairs(TUNED_PARAM_NAMES) do
        local p = p_handles[name]
        if p and SAFE_BASELINE[name] ~= nil then
            p:set(SAFE_BASELINE[name])
        end
    end
    -- Preserve original gains on axes excluded from SATU_AXES if already backed up
    for _, ax in ipairs(AXIS_LIST) do
        if (axes_mask & ax.bit) == 0 then
            if ax.kind == "rot" then
                for _, suf in ipairs({ "_P", "_I", "_D" }) do
                    local rn = "ATC_RAT_" .. ax.name .. suf
                    if p_handles[rn] and saved_vals[rn] then
                        p_handles[rn]:set(saved_vals[rn])
                    end
                end
                local an = "ATC_ANG_" .. ax.name .. "_P"
                if p_handles[an] and saved_vals[an] then
                    p_handles[an]:set(saved_vals[an])
                end
            end
        end
    end
end

local function restore_params(reason)
    clear_excitations()
    if has_backup then
        for _, name in ipairs(TUNED_PARAM_NAMES) do
            if p_handles[name] and saved_vals[name] ~= nil then
                p_handles[name]:set(saved_vals[name])
            end
        end
        has_backup = false
    end
    state = "IDLE"
    gcs:send_text(MAV_SEVERITY_WARNING, "SATU: restored (" .. reason .. ")")
end

local function save_tuned_params()
    if not has_backup then
        gcs:send_text(MAV_SEVERITY_WARNING, "SATU: nothing to save")
        return
    end
    for _, name in ipairs(TUNED_PARAM_NAMES) do
        if p_handles[name] and tuned_vals[name] ~= nil then
            p_handles[name]:set_and_save(tuned_vals[name])
            saved_vals[name] = tuned_vals[name]
        end
    end
    has_backup = false
    state = "IDLE"
    gcs:send_text(MAV_SEVERITY_INFO, "SATU: saved")
end

local function get_rot_angle_and_rate(idx)
    local gyro = ahrs:get_gyro()
    if not gyro then
        return 0.0, 0.0
    end
    if idx == 1 then
        return ahrs:get_roll_rad(), gyro:x()
    elseif idx == 2 then
        return ahrs:get_pitch_rad(), gyro:y()
    else
        return ahrs:get_yaw_rad(), gyro:z()
    end
end

local function set_cmd_axis(idx, val)
    CMD_VEC:x(idx == 1 and val or 0.0)
    CMD_VEC:y(idx == 2 and val or 0.0)
    CMD_VEC:z(idx == 3 and val or 0.0)
    AC_AttitudeControl:set_sysid_actuator(CMD_VEC)
end

local function start_next_axis()
    clear_excitations()
    if queue_pos > #axis_queue then
        for _, name in ipairs(TUNED_PARAM_NAMES) do
            if p_handles[name] then
                tuned_vals[name] = p_handles[name]:get()
            end
        end
        state = "DONE"
        gcs:send_text(MAV_SEVERITY_INFO, "SATU: done")
        return
    end

    local ax = axis_queue[queue_pos]
    state_start_ms = now_ms()
    if ax.kind == "rot" then
        -- Zero active axis rate PID so scrambled gains do not bias relay ID
        p_handles["ATC_RAT_" .. ax.name .. "_P"]:set(0.0)
        p_handles["ATC_RAT_" .. ax.name .. "_I"]:set(0.0)
        p_handles["ATC_RAT_" .. ax.name .. "_D"]:set(0.0)

        local ang, _ = get_rot_angle_and_rate(ax.idx)
        relay_theta0 = ang
        relay_sign = 1
        relay_switch_ms = state_start_ms
        relay_peak_rate = 0.0
        relay_half_periods = {}
        relay_peak_rates = {}
        state = "ROT_RELAY"
    else
        p_handles["PSC_D_POS_P"]:set(2.0)
        p_handles["PSC_D_VEL_P"]:set(5.0)
        p_handles["PSC_D_VEL_I"]:set(0.0)
        p_handles["PSC_D_ACC_P"]:set(0.05)
        p_handles["PSC_D_ACC_I"]:set(0.01)
        dep_thr0_sum = 0.0
        dep_acc0_sum = 0.0
        dep_base_cnt = 0
        dep_dacc_sum = 0.0
        dep_dthr_sum = 0.0
        dep_max_srate = 0.0
        state = "DEP_BASE"
    end
end

local function start_tune()
    if not arming:is_armed() or vehicle:get_mode() ~= ALT_HOLD_MODE then
        gcs:send_text(MAV_SEVERITY_WARNING, "SATU: arm in ALT_HOLD first")
        return
    end

    local frame_cfg = param:get("FRAME_CONFIG") or 1
    local axes_mask = SATU_AXES:get()
    if frame_cfg == 1 then
        -- 6-thruster SUB_FRAME_VECTORED has zero pitch authority
        axes_mask = axes_mask & (~2)
    end

    axis_queue = {}
    for _, ax in ipairs(AXIS_LIST) do
        if (axes_mask & ax.bit) ~= 0 then
            if ax.kind == "rot" or poscontrol:D_is_active() then
                table.insert(axis_queue, ax)
            end
        end
    end
    if #axis_queue == 0 then
        gcs:send_text(MAV_SEVERITY_WARNING, "SATU: no active axes")
        return
    end

    snapshot_params()
    apply_safe_baseline(axes_mask)
    tuned_vals = {}
    queue_pos = 1
    gcs:send_text(MAV_SEVERITY_INFO, "SATU: start")
    start_next_axis()
end

local function step_rot_relay(ax, tnow)
    local ang, rate = get_rot_angle_and_rate(ax.idx)
    local amp = clamp(SATU_AMP_ATT:get(), 0.05, 0.6)
    local eps = 0.12
    local omega_ref = clamp(1.5 * wrap_pi(relay_theta0 - ang), -0.25, 0.25)

    local abs_err = math.abs(rate - omega_ref)
    if abs_err > relay_peak_rate then
        relay_peak_rate = abs_err
    end

    local switched = false
    if relay_sign > 0 and rate > omega_ref + eps then
        switched = true
        relay_sign = -1
    elseif relay_sign < 0 and rate < omega_ref - eps then
        switched = true
        relay_sign = 1
    end

    if switched then
        local half_t = (tnow - relay_switch_ms) * 0.001
        relay_switch_ms = tnow
        if half_t > 0.04 and half_t < 4.0 then
            table.insert(relay_half_periods, half_t)
            table.insert(relay_peak_rates, math.max(relay_peak_rate, eps))
        end
        relay_peak_rate = 0.0
    end

    local u = relay_sign * amp
    set_cmd_axis(ax.idx, u)

    local r_sr, p_sr, y_sr = AC_AttitudeControl:get_rpy_srate()
    local srate = ax.idx == 1 and r_sr or (ax.idx == 2 and p_sr or y_sr)
    local mout = ax.idx == 1 and motors:get_roll() or (ax.idx == 2 and motors:get_pitch() or motors:get_yaw())
    logger:write("SATU", "Ax,St,Cmd,Meas,Targ,Out,SRat", "BBfffff", "---rrmn", "-------",
        ax.id, 1, u, rate, omega_ref, mout, srate)

    if #relay_half_periods >= 6 or (tnow - state_start_ms) > 12000 then
        clear_excitations()
        if #relay_half_periods < 3 then
            restore_params(ax.name .. " timeout")
            return
        end

        -- Discard first 2 transient half-cycles
        local sum_hp, sum_amp, cnt = 0.0, 0.0, 0
        for i = 3, #relay_half_periods do
            sum_hp = sum_hp + relay_half_periods[i]
            sum_amp = sum_amp + relay_peak_rates[i]
            cnt = cnt + 1
        end
        local tu = 2.0 * (sum_hp / cnt)
        local a_omega = math.max(sum_amp / cnt, 0.05)
        local ku = (4.0 * amp) / (math.pi * a_omega)

        local kp = clamp(ku / 3.0, 0.02, 0.60)
        local ki = clamp(kp * (ax.name == "YAW" and 0.15 or 0.60), 0.005, 0.40)
        local kd = ax.name == "YAW" and 0.0 or clamp(kp * tu / 8.0, 0.0005, 0.02)
        local ang_p = clamp((2.0 * math.pi) / (tu * 4.0), 2.5, 8.0)

        p_handles["ATC_RAT_" .. ax.name .. "_P"]:set(kp)
        p_handles["ATC_RAT_" .. ax.name .. "_I"]:set(ki)
        p_handles["ATC_RAT_" .. ax.name .. "_D"]:set(kd)
        p_handles["ATC_ANG_" .. ax.name .. "_P"]:set(ang_p)

        gcs:send_text(MAV_SEVERITY_INFO,
            string.format("SATU: %s P=%.3f I=%.3f D=%.4f AP=%.1f", ax.name, kp, ki, kd, ang_p))
        state_start_ms = tnow
        state = "ROT_SETTLE"
    end
end

local function step_dep_base(tnow)
    local acc_ef = ahrs:get_accel_ef()
    if acc_ef then
        dep_thr0_sum = dep_thr0_sum + motors:get_throttle()
        dep_acc0_sum = dep_acc0_sum + (acc_ef:z() + GRAVITY_MSS)
        dep_base_cnt = dep_base_cnt + 1
    end
    if (tnow - state_start_ms) >= 500 and dep_base_cnt > 0 then
        dep_thr0 = dep_thr0_sum / dep_base_cnt
        dep_acc0 = dep_acc0_sum / dep_base_cnt
        state_start_ms = tnow
        state = "DEP_STEP"
    end
end

local function step_dep_step(ax, tnow)
    local elapsed = tnow - state_start_ms
    local amp_d = clamp(SATU_AMP_D:get(), 0.1, 1.5)
    local off_z = 0.0
    if elapsed < 2000 then
        off_z = amp_d
    elseif elapsed < 4000 then
        off_z = -amp_d
    end

    POS_OFF_VEC:x(0)
    POS_OFF_VEC:y(0)
    POS_OFF_VEC:z(off_z)
    poscontrol:set_posvelaccel_offset(POS_OFF_VEC, ZERO_VEC, ZERO_VEC)

    local acc_ef = ahrs:get_accel_ef()
    local est_acc_d = acc_ef and (acc_ef:z() + GRAVITY_MSS) or dep_acc0
    local thr = motors:get_throttle()
    local d_thr = math.abs(thr - dep_thr0)
    local d_acc = math.abs(est_acc_d - dep_acc0)
    if elapsed < 4000 and d_thr > 0.04 then
        dep_dthr_sum = dep_dthr_sum + d_thr
        dep_dacc_sum = dep_dacc_sum + d_acc
    end

    local srate = poscontrol:get_accel_d_srate()
    if srate > dep_max_srate then
        dep_max_srate = srate
    end
    local vel_d = ahrs:get_vert_pos_rate_D() or 0.0
    logger:write("SATU", "Ax,St,Cmd,Meas,Targ,Out,SRat", "BBfffff", "---rrmn", "-------",
        ax.id, 2, off_z, est_acc_d, vel_d, thr, srate)

    if elapsed >= 5500 then
        clear_excitations()
        local b_z = dep_dthr_sum > 0.2 and clamp(dep_dacc_sum / dep_dthr_sum, 1.0, 30.0) or 8.0
        local acc_p = clamp(0.4 / b_z, 0.02, 0.20)
        if dep_max_srate > 5.0 then
            acc_p = clamp(acc_p * 0.75, 0.02, 0.20)
        end
        local acc_i = clamp(0.2 * acc_p, 0.004, 0.05)
        local vel_p = clamp(6.0 * (8.0 / b_z)^0.25, 2.0, 10.0)
        local pos_p = clamp(2.5, 1.0, 5.0)

        p_handles["PSC_D_ACC_P"]:set(acc_p)
        p_handles["PSC_D_ACC_I"]:set(acc_i)
        p_handles["PSC_D_VEL_P"]:set(vel_p)
        p_handles["PSC_D_POS_P"]:set(pos_p)

        gcs:send_text(MAV_SEVERITY_INFO,
            string.format("SATU: D AP=%.3f AI=%.3f VP=%.2f PP=%.2f", acc_p, acc_i, vel_p, pos_p))
        queue_pos = queue_pos + 1
        start_next_axis()
    end
end

local function update()
    if SATU_ENABLE:get() < 1 then
        if has_backup then
            restore_params("disabled")
        end
        return update, DT_MS
    end

    local cmd = SATU_CMD:get()
    if cmd ~= last_cmd then
        last_cmd = cmd
        if cmd == 1 then
            start_tune()
        elseif cmd == 2 then
            save_tuned_params()
        elseif cmd == 3 then
            restore_params("user undo")
        end
    end

    -- Optional joystick script button 1 toggle: IDLE -> start, DONE -> save
    if sub:get_and_clear_button_count(1) > 0 then
        if state == "IDLE" then
            start_tune()
        elseif state == "DONE" then
            save_tuned_params()
        end
    end

    if state == "IDLE" or state == "DONE" then
        return update, DT_MS
    end

    if not arming:is_armed() or vehicle:get_mode() ~= ALT_HOLD_MODE then
        restore_params("mode/disarm")
        return update, DT_MS
    end

    if AC_AttitudeControl:get_att_error_angle_deg() > SATU_ANG_MAX:get() then
        restore_params("attitude limit")
        return update, DT_MS
    end

    local tnow = now_ms()
    local ax = axis_queue[queue_pos]
    if state == "ROT_RELAY" then
        step_rot_relay(ax, tnow)
    elseif state == "ROT_SETTLE" then
        if (tnow - state_start_ms) >= 800 then
            queue_pos = queue_pos + 1
            start_next_axis()
        end
    elseif state == "DEP_BASE" then
        step_dep_base(tnow)
    elseif state == "DEP_STEP" then
        step_dep_step(ax, tnow)
    end

    return update, DT_MS
end

bind_params()
SATU_CMD:set_and_save(0)
last_cmd = 0
gcs:send_text(MAV_SEVERITY_INFO, "SATU: loaded")
return update, 500
