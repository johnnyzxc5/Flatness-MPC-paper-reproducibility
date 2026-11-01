function check_prediction_models(campaign,here,root)
% Model identities and local-map accuracy on existing runs, without rerunning them.
addpath(fullfile(root,'benchmark'),fullfile(root,'benchmark','generated'), ...
    fullfile(root,'benchmark_v5'),fullfile(root,'benchmark_v6'));
maxNumCompThreads(1);
files=dir(fullfile(campaign,'*.mat'));
identity=struct([]); horizons=struct([]); anchors=struct([]);
selected={'healthy','shape1_onset1','shape2_onset2','limited_authority','mass+30','initial','random7001','random7009'};
for fi=1:numel(files)
    data=load(fullfile(files(fi).folder,files(fi).name),'r'); rr=data.r;
    n=rr.ticks; ns=round(rr.config.Ts/rr.config.h);
    sample=unique(round(linspace(1,n,12)));
    for k=sample
        x=rr.raw.x(:,k); u=rr.raw.u(:,k); an=rr.raw.fine_ddq(:,1+(k-1)*ns);
        [Mn,bn]=ftmpc_dynamics_mex(x(1:6),x(7:12),rr.nominal_model);
        [Mr,br]=ftmpc_dynamics_mex(x(1:6),x(7:12),rr.plant);
        ht=rr.raw.true_health(:,k); he=rr.raw.health(:,k); estimate=rr.raw.disturbance(:,k);
        equivalent=(Mr-Mn)*an+(br-bn)+(he-ht).*u;
        physical_error=Mr*an+br-ht.*u;
        lumped_error=Mn*an+bn-(he.*u-equivalent);
        % Independent direct dynamics at the compensated base point.
        tau=he.*u; model_net=Mn\(tau-estimate-bn);
        error_formula=Mn\(estimate-equivalent);
        row=struct('id',rr.id,'tick',k,'time_s',rr.raw.tc(k), ...
            'physical_balance_residual_Nm',max(abs(physical_error)), ...
            'equivalent_disturbance_identity_residual_Nm',max(abs(lumped_error)), ...
            'acceleration_residual_identity',max(abs((an-model_net)-error_formula)), ...
            'equivalent_disturbance_norm_Nm',norm(equivalent), ...
            'estimate_residual_norm_Nm',norm(estimate-equivalent), ...
            'uncancelled_acceleration_error_norm',norm(an-model_net));
        identity=[identity;row]; %#ok<AGROW>
    end
    label=erase(rr.id,[rr.original_reference.profile '_']); label=erase(label,['_' rr.controller]);
    if ~strcmp(rr.controller,'Observer') || ~ismember(label,selected), continue; end
    p=ftv5.template(rr.path,rr.nominal_model,rr.config);
    times=[0 .08 .1 .5 rr.fault(1) rr.fault(1)+.02 rr.fault(2) .25*rr.Tnom .5*rr.Tnom .75*rr.Tnom rr.Tnom];
    sample=unique(max(1,min(n,round(times/rr.config.Ts)+1)));
    for k=sample
        t=rr.raw.tc(k); [plan,start]=current_plan(rr,t);
        ref=ftv5.local_reference(plan,t-start,rr.path,rr.nominal_model,rr.config);
        x=rr.raw.measured(:,k); estimate=rr.raw.disturbance(:,k); p.disturbance=estimate;
        health=rr.raw.predicted_health(:,:,k);
        if k==1
            [~,previous]=ftmpc_dynamics_mex(x(1:6),x(7:12),rr.nominal_model);
            previous=max(-rr.nominal_model.taumax,min(rr.nominal_model.taumax,previous));
        else, previous=rr.raw.u(:,k-1); end
        [~,log,d]=ftv6.step(p,'Observer',ref,x,health,previous,rr.nominal_model);
        assert(log(2)==0,'Selected original Flatness point unexpectedly infeasible');
        [M0,b0]=ftmpc_dynamics_mex(x(1:6),x(7:12),rr.nominal_model);
        ta=M0*ref.ddq(:,1)+b0;
        xs=ftmpc_integrate_mex(x,ta,0,.001,20,rr.nominal_model,[10;11;1]);
        abar=(xs(7:12,end)-x(7:12))/rr.config.Ts;
        anchor_error=max(abs(d.M*abar+(d.bias-estimate)-ta));
        xr=[ref.q(:,1);ref.dq(:,1)]; tau0=ref.tau(:,1);
        [~,~,~,Ac,Bc]=ftmpc.linearize(xr,tau0,rr.nominal_model,rr.config.Ts);
        numeric=zeros(12); epsx=1e-5;
        for j=1:12
            xp=xr; xm=xr; xp(j)=xp(j)+epsx; xm(j)=xm(j)-epsx;
            numeric(:,j)=(net_rhs(xp,tau0+estimate,estimate,rr.nominal_model)- ...
                net_rhs(xm,tau0+estimate,estimate,rr.nominal_model))/(2*epsx);
        end
        anchors=[anchors;struct('id',rr.id,'tick',k,'anchor_torque_error_Nm',anchor_error, ...
            'net_compensated_jacobian_difference',max(abs(Ac-numeric),[],'all'), ...
            'input_jacobian_norm',norm(Bc,'fro'))]; %#ok<AGROW>
        virtual=x; physical=x;
        for j=1:rr.config.Np
            ix=(min(j,rr.config.Nc)-1)*6+(1:6); v=d.decision(ix);
            net_tau=d.M*v+d.bias-estimate;
            [Mv,bv]=ftmpc_dynamics_mex(virtual(1:6),virtual(7:12),rr.nominal_model);
            torque_error=net_tau-(Mv*v+bv);
            xs=ftmpc_integrate_mex(physical,net_tau,0,.001,20,rr.nominal_model,[10;11;1]);
            next=xs(:,end); mean_acc=(next(7:12)-physical(7:12))/rr.config.Ts;
            virtual=[virtual(1:6)+rr.config.Ts*virtual(7:12)+.5*rr.config.Ts^2*v;virtual(7:12)+rr.config.Ts*v];
            row=struct('id',rr.id,'tick',k,'time_s',t,'stage',j,'prediction_time_s',j*rr.config.Ts, ...
                'map_torque_error_norm_Nm',norm(torque_error), ...
                'map_torque_error_normalized_max',max(abs(torque_error)./rr.nominal_model.taumax), ...
                'mean_acceleration_error_norm',norm(mean_acc-v), ...
                'position_prediction_error_norm_rad',norm(next(1:6)-virtual(1:6)), ...
                'velocity_prediction_error_norm_rad_s',norm(next(7:12)-virtual(7:12)));
            horizons=[horizons;row]; %#ok<AGROW>
            physical=next;
        end
    end
    fprintf('Map accuracy checked %s\n',rr.id);
end
writetable(struct2table(identity),fullfile(here,'equivalent_disturbance_checks.csv'));
writetable(struct2table(anchors),fullfile(here,'anchor_and_compensated_jacobian_checks.csv'));
writetable(struct2table(horizons),fullfile(here,'local_map_horizon_error.csv'));
assert(max([identity.physical_balance_residual_Nm])<1e-8);
assert(max([identity.equivalent_disturbance_identity_residual_Nm])<1e-8);
assert(max([identity.acceleration_residual_identity])<1e-8);
assert(max([anchors.anchor_torque_error_Nm])<1e-8);
assert(max([anchors.net_compensated_jacobian_difference])<1e-7);
fprintf('MODEL_CHECKS_COMPLETE runs=%d identity_samples=%d map_samples=%d horizon_rows=%d\n', ...
    numel(files),numel(identity),numel(anchors),numel(horizons));
end

function [plan,start]=current_plan(r,t)
plan=ftv5.phase_plan(0,0,0,r.Tnom); start=0;
for i=1:numel(r.events)
    e=r.events{i};
    if e.time<=t+1e-10 && ~isempty(e.candidate), plan=e.candidate; start=e.time; end
end
end

function dx=net_rhs(x,tau,dist,m)
[M,b]=ftmpc_dynamics_mex(x(1:6),x(7:12),m);
dx=[x(7:12);M\(tau-dist-b)];
end
