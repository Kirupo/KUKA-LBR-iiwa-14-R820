% run_tests.m
mdl = 'AssemMain'; load_system(mdl);
init_params; T = 3; nJ = 7;
fprintf('Kp = %s\nKd = %s\n', mat2str(Kp,4), mat2str(Kd,4));

% Test 1: hold (shows gravity sag)
dq = zeros(1,nJ);
tic; hold_out = sim(mdl,'StopTime',num2str(T)); fprintf('Hold run: %.1f s\n', toc);
sag = arrayfun(@(i) hold_out.(sprintf('q%d',i)).Data(end) - q0(i), 1:nJ);

% Test 2: one joint at a time, 0.1 rad
single = cell(1,nJ);
for i = 1:nJ
    dq = zeros(1,nJ); dq(i) = 0.1;
    single{i} = sim(mdl,'StopTime',num2str(T));
end

% Test 3: all joints together (shows coupling)
dq = 0.1*ones(1,nJ);
all_out = sim(mdl,'StopTime',num2str(T));

% Metrics
tu = (tstep:0.001:T)';
OS=zeros(nJ,2); TS=zeros(nJ,2); ESS=zeros(nJ,2);
for i = 1:nJ
    for c = 1:2
        if c==1, o = single{i}; else, o = all_out; end
        y = getq(o, sprintf('q%d',i), tu);
        S = stepinfo(y, tu, q0(i)+0.1, q0(i), 'SettlingTimeThreshold', 0.02);
        OS(i,c) = S.Overshoot; TS(i,c) = S.SettlingTime; ESS(i,c) = q0(i)+0.1 - y(end);
    end
end
R = table((1:nJ)', sag', OS(:,1), TS(:,1), ESS(:,1), OS(:,2), TS(:,2), ESS(:,2), ...
  'VariableNames',{'J','hold_sag_rad','OS_single_pct','Ts_single_s','ess_single_rad','OS_all_pct','Ts_all_s','ess_all_rad'});
disp(R);

figure;
for i = 1:nJ
    subplot(3,3,i); hold on;
    r  = single{i}.(sprintf('ref%d',i));
    q1 = single{i}.(sprintf('q%d',i));
    qa = all_out.(sprintf('q%d',i));
    plot(r.Time, squeeze(r.Data),'k--'); plot(q1.Time, squeeze(q1.Data)); plot(qa.Time, squeeze(qa.Data));
    title(sprintf('A%d',i)); xlabel('t (s)'); ylabel('rad'); grid on;
    if i==1, legend('ref','single','all together'); end
end

function y = getq(o, name, tu)
    q = o.(name);
    [t, ia] = unique(q.Time);          % variable-step output can repeat times
    d = squeeze(q.Data); y = interp1(t, d(ia), tu);
end