function [deltaAdd, ctrlState] = ctrl_lateral(yawRateRef, yawRate, slipAngle, vx, ctrlState, CTRL, LIM, dt)

    % ----- state 초기화 -----
    if isempty(ctrlState) || ~isstruct(ctrlState)
        ctrlState = struct();
    end
    if ~isfield(ctrlState, 'intError')
        ctrlState.intError = 0;
    end
    if ~isfield(ctrlState, 'prevError')
        ctrlState.prevError = 0;
    end

    % ----- gain -----
    Kp = CTRL.LAT.Kp;
    Ki = CTRL.LAT.Ki;
    Kd = CTRL.LAT.Kd;

    % 속도 스케줄링: 고속일수록 조향 보조를 약간 줄임
    vref = 15;
    speedScale = max(0.8, min(vx / vref, 2.5));

    % ----- yaw-rate PID -----
    err = yawRateRef - yawRate;

    ctrlState.intError = ctrlState.intError + err * dt;
    if isfield(CTRL.LAT, 'intMax')
        ctrlState.intError = max(-CTRL.LAT.intMax, min(CTRL.LAT.intMax, ctrlState.intError));
    else
        ctrlState.intError = max(-0.5, min(0.5, ctrlState.intError));
    end

    derr = (err - ctrlState.prevError) / max(dt, 1e-3);
    ctrlState.prevError = err;

    steerCmd = (Kp * err + Ki * ctrlState.intError + Kd * derr) / speedScale;

    % 조향각 제한
    maxSteer = LIM.MAX_STEER_ANGLE;
    steerCmd = max(-maxSteer, min(maxSteer, steerCmd));

    % ----- slip angle limiter / ESC yaw moment -----
    beta_th = 0.9 * LIM.MAX_SLIP_ANGLE;
    yawMoment = 0;

    if abs(slipAngle) > 1.2 * beta_th
        Kbeta = 2500;
        fvx = min(max(vx / 20, 0.3), 2.0);
        yawMoment = -Kbeta * sign(slipAngle) * (abs(slipAngle) - beta_th) * fvx;
    end

    % yaw moment 제한
    yawMoment = max(-4000, min(4000, yawMoment));

    deltaAdd.steerAngle = steerCmd;
    deltaAdd.yawMoment  = yawMoment;

end