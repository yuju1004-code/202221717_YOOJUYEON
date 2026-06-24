function [deltaAdd, ctrlState] = ctrl_lateral(yawRateRef, yawRate, slipAngle, vx, ctrlState, CTRL, LIM, dt)

    if isempty(ctrlState) || ~isstruct(ctrlState)
        ctrlState = struct();
    end
    if ~isfield(ctrlState, 'intError')
        ctrlState.intError = 0;
    end
    if ~isfield(ctrlState, 'prevError')
        ctrlState.prevError = 0;
    end

    Kp = CTRL.LAT.Kp;
    Ki = CTRL.LAT.Ki;
    Kd = CTRL.LAT.Kd;

    vref = 15;
    speedScale = max(0.8, min(vx / vref, 2.5));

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

    maxSteer = LIM.MAX_STEER_ANGLE;
    steerCmd = max(-maxSteer, min(maxSteer, steerCmd));

    yawMoment = 0;
    beta_th = 0.9 * LIM.MAX_SLIP_ANGLE;

    if abs(slipAngle) > beta_th
        Kbeta = 2500;
        fvx = min(max(vx / 20, 0.3), 2.0);
        yawMoment = -Kbeta * sign(slipAngle) * (abs(slipAngle) - beta_th) * fvx;
    end

    yawMoment = max(-4000, min(4000, yawMoment));

    deltaAdd.steerAngle = steerCmd;
    deltaAdd.yawMoment  = yawMoment;

end