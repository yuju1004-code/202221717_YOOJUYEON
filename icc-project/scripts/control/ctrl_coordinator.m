function actuatorCmd = ctrl_coordinator(latCmd, lonCmd, verCmd, vx, VEH, CTRL, LIM)

    % ----- steer -----
    steer = latCmd.steerAngle;
    steer = max(-LIM.MAX_STEER_ANGLE, min(LIM.MAX_STEER_ANGLE, steer));

    % ----- basic parameters -----
    if isfield(VEH, 'wheel_radius')
        rw = VEH.wheel_radius;
    elseif isfield(VEH, 'r_w')
        rw = VEH.r_w;
    else
        rw = 0.33;
    end

    if isfield(VEH, 'track_f')
        tf = VEH.track_f;
    else
        tf = 1.56;
    end
    if isfield(VEH, 'track_r')
        tr = VEH.track_r;
    else
        tr = 1.56;
    end

    % ----- longitudinal brake allocation -----
    brakeTorque = zeros(4,1);

    if lonCmd.Fx_total < 0
        totalBrakeTorque = abs(lonCmd.Fx_total) * rw;

        frontRatio = 0.60;
        rearRatio  = 0.40;

        brakeTorque(1) = totalBrakeTorque * frontRatio / 2; % FL
        brakeTorque(2) = totalBrakeTorque * frontRatio / 2; % FR
        brakeTorque(3) = totalBrakeTorque * rearRatio  / 2; % RL
        brakeTorque(4) = totalBrakeTorque * rearRatio  / 2; % RR
    end

    % ----- ESC yaw moment allocation -----
    Mz = latCmd.yawMoment;

    ratio_f = 0.6;
    dTf = abs(Mz) * ratio_f       / max(tf, 0.1) * rw;
    dTr = abs(Mz) * (1 - ratio_f) / max(tr, 0.1) * rw;

    if Mz > 0
        % positive yaw moment: left brake increase
        brakeTorque(1) = brakeTorque(1) + dTf;
        brakeTorque(3) = brakeTorque(3) + dTr;
    elseif Mz < 0
        % negative yaw moment: right brake increase
        brakeTorque(2) = brakeTorque(2) + dTf;
        brakeTorque(4) = brakeTorque(4) + dTr;
    end

    % ----- saturation -----
    brakeTorque = max(0, min(LIM.MAX_BRAKE_TRQ, brakeTorque));

    actuatorCmd.steerAngle   = steer;
    actuatorCmd.brakeTorque  = brakeTorque;
    actuatorCmd.dampingCoeff = verCmd;

end