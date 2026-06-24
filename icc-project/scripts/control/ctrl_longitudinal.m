function [forceCmd, ctrlState] = ctrl_longitudinal(vxRef, vx, ax, ctrlState, CTRL, LIM, dt)

    if isempty(ctrlState) || ~isstruct(ctrlState)
        ctrlState = struct();
    end
    if ~isfield(ctrlState, 'intError')
        ctrlState.intError = 0;
    end
    if ~isfield(ctrlState, 'prevForce')
        ctrlState.prevForce = 0;
    end

    Kp = CTRL.LON.Kp;
    Ki = CTRL.LON.Ki;

    err = vxRef - vx;

    ctrlState.intError = ctrlState.intError + err * dt;
    if isfield(CTRL.LON, 'intMax')
        ctrlState.intError = max(-CTRL.LON.intMax, min(CTRL.LON.intMax, ctrlState.intError));
    else
        ctrlState.intError = max(-20, min(20, ctrlState.intError));
    end

    Fx = Kp * err + Ki * ctrlState.intError;

    % B1 제동 시나리오 대응: vxRef가 현재 속도보다 낮으면 강한 제동
    if vxRef < vx
        brakeDemand = min(1, max(0, (vx - vxRef) / max(vx, 1)));
        Fx = -brakeDemand * 12000;
    end

    % 감속 한계 기반 제한
    m_est = 1500;
    FxMin = -m_est * abs(LIM.MAX_AX);
    FxMax =  0.3 * m_est * abs(LIM.MAX_AX);
    Fx = max(FxMin, min(FxMax, Fx));

    % jerk limit
    maxDeltaF = m_est * LIM.MAX_JERK * dt;
    Fx = max(ctrlState.prevForce - maxDeltaF, min(ctrlState.prevForce + maxDeltaF, Fx));
    ctrlState.prevForce = Fx;

    forceCmd.Fx_total = Fx;

    if Fx < 0
        forceCmd.brakeRatio = min(1, max(0, -Fx / max(abs(FxMin), 1)));
    else
        forceCmd.brakeRatio = 0;
    end

end