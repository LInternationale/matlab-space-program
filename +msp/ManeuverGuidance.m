classdef ManeuverGuidance < handle
    %MANEUVERGUIDANCE Read-only execution feedback for one maneuver plan.
    % Delivered delta-v comes only from the simulation's integrated main-
    % engine acceleration counter, never from changes in orbital velocity.
    properties (SetAccess=private)
        Plan = []
        Baseline = zeros(3,1)
        Dirty = false
    end
    properties (Access=private)
        RetimeUsesRemainingImpulse = false
    end

    methods
        function data=exportState(obj)
            data=struct('Version',1,'Plan',obj.Plan,'Baseline',obj.Baseline, ...
                'Dirty',obj.Dirty,'RetimeUsesRemainingImpulse',obj.RetimeUsesRemainingImpulse);
        end

        function importState(obj,data)
            required={'Version','Plan','Baseline','Dirty','RetimeUsesRemainingImpulse'};
            if ~isstruct(data) || ~isscalar(data) || ~all(isfield(data,required)) || ...
                    ~isequal(data.Version,1) || ~isnumeric(data.Baseline) || ~isreal(data.Baseline) || ...
                    numel(data.Baseline)~=3 || any(~isfinite(data.Baseline(:))) || ...
                    ~islogical(data.Dirty) || ~isscalar(data.Dirty) || ...
                    ~islogical(data.RetimeUsesRemainingImpulse) || ~isscalar(data.RetimeUsesRemainingImpulse)
                error('msp:Checkpoint','机动引导存档无效。');
            end
            if ~isempty(data.Plan), obj.validatePlan(data.Plan); end
            obj.Plan=data.Plan; obj.Baseline=data.Baseline(:); obj.Dirty=data.Dirty;
            obj.RetimeUsesRemainingImpulse=data.RetimeUsesRemainingImpulse;
        end

        function yes=usesRemainingImpulse(obj)
            % Read-only migration contract for a live legacy execution guide.
            yes=obj.RetimeUsesRemainingImpulse;
        end

        function build(obj,snapshot,delay,components)
            % Build first, then commit: invalid edits preserve the old plan.
            candidate=msp.ManeuverPlanner.create(snapshot,delay,components);
            baseline=obj.engineCounter(snapshot.State);
            obj.Plan=candidate;
            obj.Baseline=baseline;
            obj.Dirty=false;
            obj.RetimeUsesRemainingImpulse=false;
        end

        function markDraft(obj)
            obj.Dirty=true;
        end

        function retime(obj,snapshot,absoluteEpoch)
            % Moving a node edits its local components until a burn begins.
            % Once thrust has delivered impulse, preserve only the remaining
            % inertial impulse, expressed in the new node's local frame.
            % No property is changed until every validation/build succeeds.
            if isempty(obj.Plan)
                error('msp:PlanUnavailable','请先建立机动节点。');
            end
            if ~isnumeric(absoluteEpoch) || ~isreal(absoluteEpoch) || ...
                    ~isscalar(absoluteEpoch) || ~isfinite(absoluteEpoch)
                error('msp:InvalidManeuver','节点时刻须为有限数值。');
            end
            s=snapshot.State; previous=obj.Plan;
            delay=absoluteEpoch-s.t;
            if delay<0
                error('msp:PlanUnavailable','节点时刻已过，请选择未来轨迹上的位置。');
            end
            if string(s.phase)~="flight" || s.stage~=previous.SourceStage || ...
                    s.t<previous.SourceEpoch-1e-8
                error('msp:PlanUnavailable','当前飞行状态与原节点不一致，请重新建立机动。');
            end
            baseline=obj.engineCounter(s);
            delivered=baseline-obj.Baseline;
            components=previous.Components;
            preserveRemaining=obj.RetimeUsesRemainingImpulse || norm(delivered)>1e-10;
            if preserveRemaining
                reference=msp.ManeuverPlanner.create(snapshot,delay,zeros(3,1));
                components=reference.Basis'*(previous.DeltaVelocity-delivered);
            end
            candidate=msp.ManeuverPlanner.create(snapshot,delay,components);
            obj.Plan=candidate;
            obj.Baseline=baseline;
            obj.Dirty=false;
            obj.RetimeUsesRemainingImpulse=preserveRemaining;
        end

        function rebaseRemaining(obj,snapshot)
            % Editing an executing node starts from its remaining impulse,
            % never asks the pilot to supply the already-delivered part again.
            if isempty(obj.Plan), return; end
            epoch=obj.Plan.Epoch;
            delay=epoch-snapshot.State.t;
            if delay<0
                error('msp:PlanUnavailable','节点时刻已过，请重新计算未来节点。');
            end
            guidance=obj.describe(snapshot);
            preserveRemaining=obj.RetimeUsesRemainingImpulse || ...
                norm(obj.engineCounter(snapshot.State)-obj.Baseline)>1e-10;
            reference=msp.ManeuverPlanner.create(snapshot,delay,zeros(3,1));
            obj.build(snapshot,delay,reference.Basis'*guidance.RemainingVector);
            obj.RetimeUsesRemainingImpulse=preserveRemaining;
        end

        function clear(obj)
            obj.Plan=[];
            obj.Baseline=zeros(3,1);
            obj.Dirty=false;
            obj.RetimeUsesRemainingImpulse=false;
        end

        function vm=describe(obj,snapshot)
            vm=msp.ManeuverGuidance.describePlan(snapshot,obj.Plan,obj.Baseline,obj.Dirty);
        end
    end

    methods (Static)
        function vm=describePlan(snapshot,p,baseline,dirty)
            s=snapshot.State; w=snapshot.World;
            [available,reason,referenceName]=msp.ManeuverGuidance.availability(snapshot);
            vm=struct('Available',available,'Reason',reason,'HasPlan',~isempty(p), ...
                'TimeToNode',NaN,'RemainingDV',NaN,'DeliveredDV',0,'AlignmentDeg',NaN, ...
                'BurnSeconds',NaN,'BurnEstimateMode',"full",'BeforeApoapsis',NaN, ...
                'BeforePeriapsis',NaN,'AfterApoapsis',NaN,'AfterPeriapsis',NaN, ...
                'InclinationDeg',NaN,'BeforeInclinationDeg',NaN,'PlannedDV',NaN,'Warning',"",'Status',reason,'Phase',"empty", ...
                'CanAlign',false,'TargetDirection',[],'RemainingVector',[], ...
                'EnoughFuel',false,'EngineAvailable',false,'PredictionModel',"two-body",'ReferenceName',referenceName);
            if msp.GravityModel.isNBody(w), vm.PredictionModel="nbody"; end
            if isempty(p)
                if available, vm.Status="调整 Δv 后计算轨道预览。"; end
                return;
            end
            if isfield(p,'PredictionModel'), vm.PredictionModel=p.PredictionModel; end
            if isfield(p,'ReferenceBodyName'), vm.ReferenceName=p.ReferenceBodyName; end
            completionTolerance=max(1e-8,min(.5,.01*p.DeltaVRequired));
            delivered=msp.ManeuverGuidance.engineCounter(s)-baseline;
            remaining=p.DeltaVelocity-delivered;
            vm.RemainingVector=remaining;
            vm.RemainingDV=norm(remaining);
            if p.DeltaVRequired>1e-9
                vm.DeliveredDV=dot(delivered,p.DeltaVelocity/p.DeltaVRequired);
            end
            vm.TimeToNode=p.Epoch-s.t;
            vm.BeforeApoapsis=p.Before.Apoapsis;
            vm.BeforePeriapsis=p.Before.Periapsis;
            vm.AfterApoapsis=p.After.Apoapsis;
            vm.AfterPeriapsis=p.After.Periapsis;
            if isfield(p.Before,'InclinationDeg')
                vm.BeforeInclinationDeg=p.Before.InclinationDeg;
            end
            vm.InclinationDeg=p.After.InclinationDeg;
            vm.PlannedDV=p.DeltaVRequired;
            [vm.BurnSeconds,vm.EnoughFuel,vm.EngineAvailable,vm.BurnEstimateMode]=msp.ManeuverGuidance.estimateBurn(snapshot,vm.RemainingDV);
            if vm.RemainingDV>1e-9
                direction=remaining/vm.RemainingDV;
                q=s.q(:)/norm(s.q);
                nose=[2*(q(2)*q(4)+q(1)*q(3)); ...
                    2*(q(3)*q(4)-q(1)*q(2));1-2*(q(2)^2+q(3)^2)];
                vm.AlignmentDeg=acosd(max(-1,min(1,dot(nose,direction))));
            else
                direction=[];
                vm.AlignmentDeg=0;
            end

            firing=isfield(snapshot,'Telemetry') && isfield(snapshot.Telemetry,'thrust') ...
                && snapshot.Telemetry.thrust>0;
            warnings=strings(0,1);
            if ~vm.EngineAvailable && vm.RemainingDV>completionTolerance
                warnings(end+1)="当前没有可用的主发动机或主推进剂；仍可观察和指向节点。";
            elseif ~vm.EnoughFuel
                warnings(end+1)="当前级剩余燃料不足以完成这次机动。";
            end
            if s.stage<=2 && vm.EngineAvailable && isfield(s,'engineIgnited') && ~s.engineIgnited(s.stage)
                warnings(end+1)="当前级发动机尚未点火；先执行点火分级，再用油门控制推力。";
            end
            if p.IntersectsAtmosphere
                warnings(end+1)="预计轨迹将进入大气，请为减速和返回做好准备。";
            elseif isfield(p,'ImpactsSurface') && p.ImpactsSurface
                warnings(end+1)="预计轨迹将撞上天体表面，请调整机动。";
            end
            if norm(delivered)>.1 && vm.RemainingDV>p.DeltaVRequired+.5
                warnings(end+1)="已施加的推力偏离计划，剩余 Δv 正在增加。";
            end

            invalid="";
            if string(s.phase)~="flight"
                invalid="当前飞行已结束或尚未起飞，请重新建立机动。";
            elseif s.stage~=p.SourceStage
                invalid="飞行器已分级，原节点的推进配置已变化，请重新计算。";
            elseif ~available
                invalid="当前已不适合执行原机动，请重新规划。";
            elseif s.t<p.SourceEpoch-1e-8
                invalid="飞行状态早于该计划，请重新计算节点。";
            end
            expiration=60;
            if isfinite(p.BurnSecondsEstimate)
                expiration=max(expiration,3*p.BurnSecondsEstimate);
            end
            stale=vm.TimeToNode < -expiration && norm(delivered)<max(1e-8,min(.1,.01*p.DeltaVRequired));
            if invalid~=""
                vm.Phase="invalid"; vm.Status=invalid;
            elseif dirty
                vm.Phase="draft";
                vm.Status="参数已修改；重新计算后才能指向新的节点。";
                warnings(end+1)="地图仍显示上一次计算的轨道预览。";
            elseif stale
                vm.Phase="invalid";
                vm.Status="节点已错过且尚未点火，请重新计算。";
            elseif vm.RemainingDV<=completionTolerance
                vm.Phase="complete";
                vm.Status="机动 Δv 已达到，请自行关闭油门并检查实际轨道。";
                if p.DeltaVRequired<=1e-8
                    vm.Status="零或极小 Δv 计划，无需点火。";
                end
            else
                vm.TargetDirection=direction;
                vm.CanAlign=available;
                if firing
                    vm.Phase="burn";
                    vm.Status="正在点火；观察剩余 Δv，并自行及时关闭油门。";
                elseif vm.AlignmentDeg>5
                    vm.Phase="align";
                    vm.Status="先对准橙色机动标记；指向辅助不会点火。";
                else
                    vm.Phase="coast";
                    vm.Status="方向已对准；点火时机与油门由你控制。";
                end
            end
            vm.Warning=strjoin(warnings," ");
        end
    end

    methods (Static,Access=private)
        function validatePlan(plan)
            % Saved plans remain frozen; validating must not rebuild them or
            % erase the actual impulse already credited to their baseline.
            fields={'Epoch','SourceEpoch','SourcePosition','SourceVelocity','SourceStage', ...
                'Position','PreVelocity','DeltaVelocity','Components','Basis','Before','After', ...
                'DeltaVRequired','BurnSecondsEstimate','FuelRequired','FuelAvailable', ...
                'EngineAvailable','EnoughFuel','AvailableDeltaV','PreviewTruncated', ...
                'IntersectsAtmosphere','ImpactsSurface','CoastPath','PlannedPath', ...
                'CoastTimes','PlannedTimes','PredictionModel','ReferenceBodyId','ReferenceBodyName'};
            if ~isstruct(plan) || ~isscalar(plan) || ~all(isfield(plan,fields))
                error('msp:Checkpoint','机动节点存档不完整。');
            end
            for name=["SourcePosition","SourceVelocity","Position","PreVelocity","DeltaVelocity","Components"]
                value=plan.(name);
                if ~isnumeric(value) || ~isreal(value) || ~isequal(size(value),[3 1]) || any(~isfinite(value))
                    error('msp:Checkpoint','机动节点含无效向量。');
                end
            end
            for name=["Epoch","SourceEpoch","SourceStage","DeltaVRequired","FuelAvailable","AvailableDeltaV"]
                value=plan.(name);
                if ~msp.ManeuverGuidance.savedNumber(value) || ~isfinite(value) || value<0
                    error('msp:Checkpoint','机动节点数值无效。');
                end
            end
            for name=["BurnSecondsEstimate","FuelRequired"]
                value=plan.(name);
                if ~msp.ManeuverGuidance.savedNumber(value) || value<0
                    error('msp:Checkpoint','机动节点推进估计无效。');
                end
            end
            limit=2000;
            if isfield(plan,'ComponentLimit')
                limit=plan.ComponentLimit;
                if ~msp.ManeuverGuidance.savedNumber(limit) || ~isfinite(limit) || limit<2000
                    error('msp:Checkpoint','机动节点的速度增量范围无效。');
                end
            end
            if ~ismember(plan.SourceStage,[1 2 3]) || plan.SourceEpoch>plan.Epoch || ...
                    plan.Epoch-plan.SourceEpoch>msp.ManeuverPlanner.MaximumDelay+1e-8 || ...
                    any(abs(plan.Components)>limit) || norm(plan.Position)==0 || norm(plan.SourcePosition)==0
                error('msp:Checkpoint','机动节点时刻或推进配置无效。');
            end
            basis=plan.Basis;
            if ~isnumeric(basis) || ~isreal(basis) || ~isequal(size(basis),[3 3]) || ...
                    any(~isfinite(basis(:))) || norm(basis'*basis-eye(3),'fro')>1e-7 || ...
                    norm(plan.DeltaVelocity-basis*plan.Components)>1e-7*max(1,plan.DeltaVRequired) || ...
                    abs(norm(plan.DeltaVelocity)-plan.DeltaVRequired)>1e-7*max(1,plan.DeltaVRequired)
                error('msp:Checkpoint','机动节点方向与速度增量不一致。');
            end
            for name=["EngineAvailable","EnoughFuel","PreviewTruncated","IntersectsAtmosphere","ImpactsSurface"]
                if ~islogical(plan.(name)) || ~isscalar(plan.(name))
                    error('msp:Checkpoint','机动节点标志无效。');
                end
            end
            for name=["PredictionModel","ReferenceBodyId","ReferenceBodyName"]
                value=plan.(name);
                if ~((ischar(value) && isrow(value)) || (isstring(value) && isscalar(value))) || ...
                        ismissing(string(value)) || strlength(string(value))==0
                    error('msp:Checkpoint','机动节点参考信息无效。');
                end
            end
            if ~ismember(string(plan.PredictionModel),["two-body","nbody"])
                error('msp:Checkpoint','机动节点引力模型无效。');
            end
            for name=["Before","After"]
                orbit=plan.(name);
                names={'Apoapsis','Periapsis','Eccentricity','Period'};
                if name=="After" || isfield(orbit,'InclinationDeg'), names{end+1}='InclinationDeg'; end
                if ~isstruct(orbit) || ~isscalar(orbit) || ~all(isfield(orbit,names))
                    error('msp:Checkpoint','机动节点轨道参数不完整。');
                end
                for k=1:numel(names)
                    if ~msp.ManeuverGuidance.savedNumber(orbit.(names{k}))
                        error('msp:Checkpoint','机动节点轨道参数无效。');
                    end
                end
                invalidAngle=isfield(orbit,'InclinationDeg') && ...
                    (~isfinite(orbit.InclinationDeg) || orbit.InclinationDeg<0 || orbit.InclinationDeg>180);
                if ~all(isfinite([orbit.Periapsis orbit.Eccentricity])) || ...
                        orbit.Eccentricity<0 || invalidAngle || ...
                        orbit.Period<=0 || orbit.Apoapsis<orbit.Periapsis-1e-7*max(1,abs(orbit.Periapsis))
                    error('msp:Checkpoint','机动节点轨道参数范围无效。');
                end
            end
            for prefix=["Coast","Planned"]
                points=plan.(prefix+"Path"); times=plan.(prefix+"Times");
                if ~isnumeric(points) || ~isreal(points) || ~ismatrix(points) || size(points,1)~=3 || ...
                        isempty(points) || any(~isfinite(points(:))) || ...
                        ~isnumeric(times) || ~isreal(times) || ~isvector(times) || ...
                        numel(times)~=size(points,2) || any(~isfinite(times)) || any(diff(times)<0)
                    error('msp:Checkpoint','机动节点轨迹采样无效。');
                end
            end
        end

        function yes=savedNumber(value)
            yes=isnumeric(value) && isreal(value) && isscalar(value) && ~isnan(value);
        end

        function counter=engineCounter(state)
            counter=zeros(3,1);
            if isfield(state,'engineDeltaV')
                counter=state.engineDeltaV;
                if ~isnumeric(counter) || ~isreal(counter) || numel(counter)~=3 || any(~isfinite(counter(:)))
                    error('msp:InvalidManeuverState','发动机速度增量记录无效。');
                end
                counter=counter(:);
            end
        end

        function [available,reason,referenceName]=availability(snapshot)
            s=snapshot.State; w=snapshot.World;
            referenceId="";
            if isfield(s,'referenceBodyId'), referenceId=string(s.referenceBodyId); end
            if ismember(string(s.phase),["landed","crashed"]) && ...
                    isfield(s,'contactBodyId') && strlength(string(s.contactBodyId))>0
                referenceId=string(s.contactBodyId);
            else
                referenceId=msp.ReferenceFrame.select(w,s.t,s.r,referenceId);
            end
            reference=msp.ReferenceFrame.describe(w,s.t,s.r,s.v,referenceId);
            available=false; referenceName=reference.Name;
            if string(s.phase)~="flight"
                reason="离开发射台后，可在大气外规划机动。";
            elseif msp.GravityModel.isNBody(w) && msp.TrajectoryPredictor.boundaryAt(w,s.t,s.r).Kind~="none"
                reason="离开天体表面和大气层后可规划机动。";
            elseif ~msp.GravityModel.isNBody(w) && norm(s.r)<=w.Radius+w.AtmosphereHeight
                reason="离开大气层后可规划机动。";
            else
                [~,valid]=msp.NavigationFrame.basis(reference.Position,reference.Velocity);
                if ~all(valid)
                    reason="当前近似径向运动，无法定义完整机动方向。";
                else
                    available=true; reason="";
                end
            end
        end

        function [seconds,enough,engine,mode]=estimateBurn(snapshot,remaining)
            s=snapshot.State; c=snapshot.Craft;
            seconds=Inf; enough=false; engine=false; mode="full";
            if remaining<=1e-9
                seconds=0; enough=true; return;
            end
            if s.stage>2, return; end
            thrusts=[c.Thrust1 c.Thrust2]; impulses=[c.Isp1 c.Isp2];
            thrust=thrusts(s.stage); exhaust=9.80665*impulses(s.stage);
            if isfield(snapshot,'Telemetry') && isfield(snapshot.Telemetry,'thrust') && ...
                    isfinite(snapshot.Telemetry.thrust) && snapshot.Telemetry.thrust>0
                thrust=snapshot.Telemetry.thrust; mode="current";
            end
            fuel=s.fuel(s.stage);
            mass=c.PayloadMass+c.Dry2+s.fuel(2)+msp.PayloadFairing.mass(c,s);
            if isfield(s,'rcsFuel'), mass=mass+s.rcsFuel; end
            if s.stage==1, mass=mass+c.Dry1+s.fuel(1); end
            required=-mass*expm1(-remaining/exhaust);
            engine=thrust>0 && fuel>0;
            enough=required<=fuel+1e-9;
            if engine, seconds=required*exhaust/thrust; end
        end
    end
end
