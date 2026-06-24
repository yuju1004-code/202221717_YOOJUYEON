function info = student_info()

    info.student_id   = '202221717';
    info.name         = '유주연';
    info.team_members = {};   % 2인 팀이면 {struct('id','...','name','...')} 추가

    info.course = '자동제어 - 2026 봄';
    info.ai_usage = 'ChatGPT used for controller tuning suggestions and MATLAB debugging';

    %% 검증 (수정 금지)
    if contains(info.student_id, 'TODO_FILL')
        warning('[student_info] 학번이 기입되지 않았습니다 — 채점 시 감점 + 매칭 불가');
    end
    if contains(info.name, 'TODO_FILL')
        warning('[student_info] 이름이 기입되지 않았습니다');
    end
end
