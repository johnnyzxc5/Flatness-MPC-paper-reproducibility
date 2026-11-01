function replay_initial_qps(campaign,here,root)
% Reconstruct existing initial-offset QPs without changing controller sources.
addpath(fullfile(root,'benchmark'),fullfile(root,'benchmark','generated'), ...
    fullfile(root,'benchmark_v5'),fullfile(root,'benchmark_v6'));
maxNumCompThreads(1);
dest=fullfile(here,'qp_probes'); if ~isfolder(dest), mkdir(dest); end
rows=struct([]); select=[1 2 3 4 5 6 10 25 50 100 250 500];
for profile={'Inertia','GravityReverse'}
    for kind={'Observer','LTVObserver'}
        id=[profile{1} '_initial_' kind{1}]; data=load(fullfile(campaign,[id '.mat']),'r'); rr=data.r;
        p=ftv5.template(rr.path,rr.nominal_model,rr.config);
        plan=ftv5.phase_plan(0,0,0,rr.Tnom);
        for k=select
            t=rr.raw.tc(k); ref=ftv5.local_reference(plan,t,rr.path,rr.nominal_model,rr.config);
            x=rr.raw.measured(:,k); p.disturbance=rr.raw.disturbance(:,k);
            if k==1
                [~,previous]=ftmpc_dynamics_mex(x(1:6),x(7:12),rr.nominal_model);
                previous=max(-rr.nominal_model.taumax,min(rr.nominal_model.taumax,previous));
            else, previous=rr.raw.u(:,k-1); end
            health=rr.raw.predicted_health(:,:,k);
            [u,log,d]=ftv6.step(p,kind{1},ref,x,health,previous,rr.nominal_model);
            [M,b]=ftmpc_dynamics_mex(x(1:6),x(7:12),rr.nominal_model);
            physical_net_acc=M\(health(:,1).*u-p.disturbance-b);
            applied_old=rr.raw.u(:,k);
            physical_original_acc=M\(health(:,1).*applied_old-p.disturbance-b);
            [~,~,~,Ac,Bc]=ftmpc.linearize([ref.q(:,1);ref.dq(:,1)],ref.tau(:,1),rr.nominal_model,rr.config.Ts);
            base=ref.tau(:,1)+p.disturbance;
            affine_acc=ref.ddq(:,1)+Ac(7:12,:)*(x-[ref.q(:,1);ref.dq(:,1)])+Bc(7:12,:)*(health(:,1).*applied_old-base);
            probe=struct('id',id,'k',k,'time',t,'H',d.H,'g',d.g,'A',d.A,'rhs',d.rhs, ...
                'decision',d.decision,'replay_log',log,'original_solver',rr.raw.solver(k,:), ...
                'original_command',applied_old,'replay_command',u,'x',x,'ref',ref, ...
                'nominal_model',rr.nominal_model,'disturbance',p.disturbance,'health',health, ...
                'physical_original_acc',physical_original_acc,'affine_acc',affine_acc,'physical_replay_acc',physical_net_acc);
            save(fullfile(dest,sprintf('%s_k%03d.mat',id,k)),'probe','-v7');
            row=struct('id',id,'tick',k,'time_s',t,'original_flag',rr.raw.solver(k,1), ...
                'original_fallback',rr.raw.solver(k,2),'replay_flag',log(1),'replay_fallback',log(2), ...
                'command_replay_difference',max(abs(applied_old-u)), ...
                'max_nominal_accel_ratio_original',max(abs(physical_original_acc)./rr.nominal_model.ddqmax), ...
                'max_affine_accel_ratio_original',max(abs(affine_acc)./rr.nominal_model.ddqmax), ...
                'max_velocity_ratio',max(abs(x(7:12))./rr.nominal_model.dqmax));
            rows=[rows;row]; %#ok<AGROW>
        end
        fprintf('Reconstructed %s\n',id);
    end
end
writetable(struct2table(rows),fullfile(here,'qp_replay_summary.csv'));
fprintf('DIAGNOSTIC_QP_REPLAY_COMPLETE %d\n',numel(rows));
end
