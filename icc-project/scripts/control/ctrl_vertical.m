function [dampingCmd, ctrlState] = ctrl_vertical(suspState, ctrlState, CTRL, dt)

    cMin = CTRL.VER.cMin;
    cMax = CTRL.VER.cMax;

    zs_dot = suspState.zs_dot(:);
    zu_dot = suspState.zu_dot(:);
    relVel = zs_dot - zu_dot;

    dampingCmd = zeros(4,1);

    for i = 1:4
        if zs_dot(i) * relVel(i) > 0
            dampingCmd(i) = cMax;
        else
            dampingCmd(i) = cMin;
        end
    end

    dampingCmd = max(cMin, min(cMax, dampingCmd));

end