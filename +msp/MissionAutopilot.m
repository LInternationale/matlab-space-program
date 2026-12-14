classdef MissionAutopilot < handle
    %MISSIONAUTOPILOT Feedback pilot; never writes a spacecraft state.
    % update supplies ordinary controls and discrete hardware commands.
    % Expensive predictions are explicit, serializable computePlan jobs.
    properties (SetAccess=private)
        Active = false
        Completed = false
        Failed = false
        Phase = "idle"
        Status = "自动执行未启用。"
        Mission = struct()
        TargetId = ""
        Plan = []
        Request = []
        Log = struct('Time',{},'Kind',{},'Message',{})
    end
    properties (Access=private)
        Baseline = zeros(3,1)
        BurnStarted = false
        BurnRole = ""
        BurnDuration = 0
        LastBurnEnd = NaN
        ArrivalEpoch = NaN
        ArrivalPosition = zeros(3,1)
        ArrivalVelocity = zeros(3,1)
        EnteredTarget = false
        LastTime = NaN
        StartedAt = NaN
        SourceWorld = []
        Sequence = 0
        TargetAltitude = NaN
        AfterStagePhase = "departure"
        LogKeys = strings(1,0)
        ObservedState = []
        TargetName = "目标天体"
        LongTransfer = false
        FlightTimeLimit = 172800
        ApproachTrimDone = false
    end

    methods
        function out=start(obj,snapshot,mission)
            required={'Strategy','TargetId'};
            if ~isstruct(mission) || ~isscalar(mission) || ~all(isfield(mission,required)) || ...
                    ~ismember(string(mission.Strategy),["orbit_return","flyby","orbit_body","land_body"])
                error('msp:AutopilotUnavailable','此任务没有可用的自动执行策略。');
            end
            if ~ismember(string(snapshot.State.phase),["pad","flight"])
                error('msp:AutopilotUnavailable','请从发射台或正在飞行的航天器启用自动执行。');
            end
            target=string(mission.TargetId);
            if ~isscalar(target) || strlength(target)==0
                error('msp:AutopilotUnavailable','请先选择任务目标天体。');
            end
            reference=msp.ReferenceFrame.describe(snapshot.World,snapshot.State.t, ...
                snapshot.State.r,snapshot.State.v,target);
            home=msp.ReferenceFrame.homeId(snapshot.World);
            obj.LongTransfer=false; obj.FlightTimeLimit=172800; obj.ApproachTrimDone=false;
            if target~=home
                parking=snapshot.World.Radius+snapshot.World.TargetAltitude;
                nominal=pi*sqrt(((parking+norm(reference.Center))/2)^3/snapshot.World.Mu);
                obj.LongTransfer=nominal>86400;
                obj.FlightTimeLimit=max(obj.FlightTimeLimit,3*nominal);
            end
            if string(mission.Strategy)=="orbit_return" && target~=home
                error('msp:AutopilotUnavailable','入轨回收任务的目标须为发射母星。');
            end
            if string(mission.Strategy)=="orbit_return" && ~msp.StackStages.hasCapsule(snapshot.Craft)
                error('msp:AutopilotUnavailable','自动入轨回收需要带降落伞的返回舱。');
            end
            if string(mission.Strategy)=="flyby" && target==home
                error('msp:AutopilotUnavailable','请选择母星之外的飞越目标。');
            end
            obj.Sequence=obj.Sequence+1;
            obj.Mission=mission; obj.TargetId=target; obj.SourceWorld=snapshot.World;
            obj.Active=true; obj.Completed=false; obj.Failed=false;
            obj.Plan=[]; obj.Request=[]; obj.BurnRole=""; obj.BurnStarted=false;
            obj.LastBurnEnd=NaN; obj.ArrivalEpoch=NaN; obj.ArrivalPosition=zeros(3,1);
            obj.ArrivalVelocity=zeros(3,1);
            obj.Baseline=snapshot.State.engineDeltaV; obj.StartedAt=snapshot.State.t;
            obj.LastTime=snapshot.State.t; obj.TargetAltitude=max(20000,reference.World.AtmosphereHeight+5000);
            obj.clearLog(); obj.ObservedState=snapshot.State;
            obj.TargetName=string(reference.World.Name);
            obj.record("start","control","自动执行接管 · 目标："+obj.TargetName);
            if isfield(mission,'TargetPeriapsisAltitude') && isfinite(mission.TargetPeriapsisAltitude)
                obj.TargetAltitude=max(reference.World.AtmosphereHeight+1000,mission.TargetPeriapsisAltitude);
            end
            obj.EnteredTarget=string(snapshot.State.referenceBodyId)==target && string(snapshot.State.phase)=="flight";
            if target~=home && string(snapshot.State.phase)=="flight"
                obj.EnteredTarget=obj.insideTarget(snapshot,target);
            end
            obj.Phase="ascent"; obj.Status="自动执行已接管。";
            if string(snapshot.State.phase)=="flight"
                if string(mission.Strategy)=="orbit_return" && string(snapshot.State.referenceBodyId)~=home
                    obj.fail("请先返回母星影响范围，再启用入轨回收自动执行。");
                elseif obj.EnteredTarget && string(mission.Strategy)=="land_body"
                    obj.prepareUpperStage(snapshot,"landing");
                elseif obj.EnteredTarget && string(mission.Strategy)=="flyby"
                    obj.Phase="approach";
                elseif obj.EnteredTarget && string(mission.Strategy)=="orbit_body"
                    if obj.boundOrbit(snapshot,target), obj.finish();
                    else, obj.askPlan("capture"); end
                elseif string(mission.Strategy)=="orbit_return" && snapshot.State.stage==3
                    if snapshot.Telemetry.homePeriapsis<snapshot.World.AtmosphereHeight
                        obj.Phase="return-coast";
                    else
                        obj.fail("返回舱已经分离，当前轨道没有返回交点，无法自动离轨。");
                    end
                elseif obj.boundOrbit(snapshot,home)
                    obj.afterAscent(snapshot);
                elseif snapshot.State.orbitAchieved || string(snapshot.State.referenceBodyId)~=home
                    if string(mission.Strategy)=="orbit_return"
                        obj.Phase="return-align";
                    else
                        obj.askPlan("approach");
                    end
                end
            end
            out=obj.output();
        end

        function stop(obj,reason)
            if nargin<2, reason="已退出自动执行，交还手动驾驶。"; end
            if obj.Active, obj.record("stop","control",string(reason)); end
            obj.Active=false; obj.Completed=false; obj.Failed=false;
            obj.Phase="manual"; obj.Status=string(reason); obj.Request=[]; obj.Plan=[];
            obj.Sequence=obj.Sequence+1;
        end

        function out=update(obj,snapshot,dt)
            if nargin<3, dt=.05; end
            if ~isnumeric(dt) || ~isreal(dt) || ~isscalar(dt) || ~isfinite(dt) || dt<0
                error('msp:InvalidAutopilot','控制步长必须为非负有限数。');
            end
            out=obj.output();
            if ~obj.Active, return; end
            s=snapshot.State; t=snapshot.Telemetry;
            if ~isequaln(snapshot.World,obj.SourceWorld) || s.t<obj.LastTime-1e-8
                obj.fail("飞行状态或世界已改变，请重新启用自动执行。"); out=obj.output(); return;
            end
            obj.LastTime=s.t;
            obj.observeFlight(snapshot);
            if s.phase=="crashed"
                obj.fail("航天器已坠毁，自动执行结束。"); out=obj.output(); return;
            elseif s.phase=="landed"
                if string(s.contactBodyId)==obj.TargetId && ismember(string(obj.Mission.Strategy),["orbit_return","land_body"])
                    obj.finish();
                else
                    obj.fail("航天器已在任务目标之外接地。");
                end
                out=obj.output(); return;
            end
            if s.t-obj.StartedAt>obj.FlightTimeLimit
                obj.fail("自动执行已达到本次飞行的时间上限。"); out=obj.output(); return;
            end
            if ~isempty(obj.Request)
                out=obj.fairingCommand(out,snapshot); return;
            end
            controls=out.Controls; actions=strings(0,1); warp=1; maximum=.2; coast=false;
            switch obj.Phase
                case "ascent"
                    obj.Status="自动上升：转弯、分级并建立停泊轨道。";
                    controls.sas="ascent"; controls.throttle=1; warp=5; maximum=1;
                    if s.phase=="pad" && ~s.launched, actions="launch"; end
                    if s.phase=="flight" && obj.boundOrbit(snapshot,msp.ReferenceFrame.homeId(snapshot.World))
                        controls.throttle=0; controls.sas="hold";
                        obj.afterAscent(snapshot);
                    elseif s.phase=="flight" && s.stage>=2 && s.fuel(2)<=1e-6
                        obj.fail("推进剂耗尽，未能建立停泊轨道。");
                    elseif s.orbitAchieved
                        % Large configured worlds can require more clearance
                        % than the general launch assist's initial orbit.
                        controls.sas="prograde"; controls.throttle=.3;
                        actions=obj.ignition(s); maximum=.1;
                    end
                case "return-align"
                    obj.record("return-align","guidance","离轨准备 · 对准轨道逆向，等待姿态稳定。");
                    obj.Status="自动返回：对准逆行方向。";
                    controls.sas="retrograde"; maximum=.2;
                    reference=msp.ReferenceFrame.navigation(snapshot);
                    if norm(reference.Velocity)>0 && obj.alignment(s.q,-reference.Velocity)<3 && norm(s.omega)<.08
                        obj.Phase="return-burn";
                    end
                case "prepare-upper"
                    obj.Status="自动分级：分离助推级，保留上面级推进剂。";
                    if s.stage==1
                        actions="separate";
                    elseif s.stage==2
                        obj.prepareUpperStage(snapshot,obj.AfterStagePhase);
                    else
                        obj.fail("上面级已经分离，无法继续动力飞行。");
                    end
                case "return-burn"
                    obj.record("return-burn","burn","离轨制动点火指令 · 降低母星近地点。");
                    obj.Status="自动返回：降低近地点。";
                    controls.sas="retrograde"; controls.throttle=.3; maximum=.1;
                    if t.homePeriapsis<5000
                        obj.record("return-cutoff","burn","离轨制动关机 · 返回轨迹已达到目标近地点。");
                        controls.throttle=0; obj.Phase="return-separate";
                    else
                        actions=obj.ignition(s);
                        obj.requirePropulsion(snapshot);
                    end
                case "return-separate"
                    obj.Status="自动返回：分离返回舱。";
                    controls.sas="retrograde";
                    if s.stage<3, actions="separate";
                    else, obj.Phase="return-coast"; end
                case "return-coast"
                    obj.Status="自动返回：监视下降速度与开伞窗口。";
                    controls.sas="retrograde"; maximum=1; warp=50;
                    if t.environmentAltitude<8000, warp=5; end
                    if t.environmentAltitude<100, warp=1; maximum=.2; end
                    if ~s.chute && t.environmentAltitude<2000 && t.environmentSurfaceSpeed<400 && ...
                            t.dynamicPressure<19000 && t.environmentAtmosphereHeight>0
                        actions="chute";
                    end
                case "burn"
                    [controls,actions,warp,maximum]=obj.burnControls(snapshot,dt);
                    if obj.LongTransfer && ~isempty(obj.Plan) && ~obj.BurnStarted
                        wait=obj.Plan.Epoch-.5*obj.BurnDuration-s.t;
                        if wait>120
                            coast=true; warp=1e5; maximum=min(1800,wait-90);
                        end
                    end
                case "correction-wait"
                    obj.Status="转移滑行：准备中途轨迹校正。";
                    controls.sas="prograde"; warp=100; maximum=5;
                    if obj.LongTransfer
                        coast=true; warp=1e4; maximum=max(.1,obj.LastBurnEnd+60-s.t);
                    end
                    if s.t>=obj.LastBurnEnd+60
                        if obj.ArrivalEpoch-s.t>180, obj.askPlan("correction");
                        else, obj.Phase="approach"; end
                    end
                case "approach"
                    obj.Status="自动交会：接近目标天体。";
                    controls.sas="prograde"; warp=100; maximum=5;
                    inside=obj.insideTarget(snapshot,obj.TargetId);
                    if inside, obj.EnteredTarget=true; warp=10; maximum=1; end
                    waitForCapture=obj.LongTransfer && isfinite(obj.ArrivalEpoch) && ...
                        obj.ArrivalEpoch-s.t>10800;
                    if obj.LongTransfer && (~inside || waitForCapture)
                        coast=true; warp=1e5; maximum=min(1800,max(1,obj.ArrivalEpoch-s.t-10800));
                    end
                    if obj.LongTransfer && ~obj.ApproachTrimDone && isfinite(obj.ArrivalEpoch) && ...
                            obj.ArrivalEpoch-s.t<=86400 && obj.ArrivalEpoch-s.t>43200
                        % Refine targeting after the long coast. A sub-m/s
                        % cutoff residual can move lunar periapsis by hundreds
                        % of km after days of flight.
                        obj.ApproachTrimDone=true; obj.askPlan("correction");
                    elseif string(obj.Mission.Strategy)=="flyby"
                        if obj.EnteredTarget && ~inside, obj.finish(); end
                    elseif inside && ~waitForCapture
                        if obj.boundOrbit(snapshot,obj.TargetId)
                            if string(obj.Mission.Strategy)=="land_body", obj.Phase="landing";
                            else, obj.finish(); end
                        else
                            obj.askPlan("capture");
                        end
                    elseif isfinite(obj.ArrivalEpoch) && s.t>obj.ArrivalEpoch+3600
                        obj.fail("未能进入目标天体的影响范围，请检查实际轨迹。");
                    end
                case "landing"
                    obj.record("landing","guidance","动力下降引导 · 地速反向对准，消除水平速度。");
                    obj.Status="自动着陆：消除地速并控制下降。";
                    landing=msp.LandingGuidance.describe(snapshot,obj.TargetId);
                    if ~landing.CanLand
                        obj.fail("当前航天器无法进行动力着陆，请检查着陆器与推进剂。");
                    else
                        controls=msp.LandingGuidance.controls(snapshot,obj.TargetId);
                        actions=obj.ignition(s); warp=5; maximum=.1;
                        if obj.LongTransfer && landing.Altitude>1000, warp=50; maximum=.5; end
                        if landing.Altitude<100, warp=1; maximum=.05; end
                    end
                otherwise
                    obj.fail("自动执行阶段无效，请重新选择任务。");
            end
            out=obj.output();
            if obj.Active && isempty(obj.Request)
                out.Controls=controls; out.Actions=actions; out.Warp=warp; out.MaxStepSeconds=maximum;
                out.Coast=coast;
            end
            if obj.Phase=="burn" && ~isempty(obj.Plan)
                out.RemainingVector=obj.Plan.DeltaVelocity-(s.engineDeltaV-obj.Baseline);
                out.RemainingDV=norm(out.RemainingVector);
                out.TimeToNode=obj.Plan.Epoch-s.t;
            end
            out=obj.fairingCommand(out,snapshot);
        end

        function out=describe(obj)
            out=obj.output();
            out.Log=obj.Log;
        end

        function vm=executionForecast(obj,snapshot,vm)
            % An idle pilot has no burn of its own. Reuse the empty manual
            % view unless a queued manual maneuver needs to be hidden.
            if obj.Phase=="burn" && ~isempty(obj.Plan)
                vm=msp.ManeuverGuidance.describePlan(snapshot,obj.Plan,obj.Baseline,false);
            elseif vm.HasPlan
                vm=msp.ManeuverGuidance.describePlan(snapshot,[],[],false);
            end
            vm.Automatic=true;
            vm.Status=obj.Status;
            if vm.HasPlan
                % Automatic burns straddle the node; display the pilot's ignition window.
                vm.TimeToIgnition=vm.TimeToNode-.5*obj.BurnDuration;
            end
        end

        function clearLog(obj)
            obj.Log=struct('Time',{},'Kind',{},'Message',{});
            obj.LogKeys=strings(1,0); obj.ObservedState=[];
        end

        function [plan,forecast]=preview(obj,snapshot)
            % Keep the original node for its marker and arrival countdown.
            % The forecast applies only the impulse not yet delivered by
            % the engines, just like an executing manual maneuver queue.
            plan=[]; forecast=[];
            if ~obj.Active || obj.Phase~="burn" || isempty(obj.Plan), return; end
            plan=obj.Plan; forecast=plan;
            remaining=plan.DeltaVelocity(:)-(snapshot.State.engineDeltaV(:)-obj.Baseline(:));
            forecast.DeltaVelocity=remaining;
            forecast.DeltaVRequired=norm(remaining);
            forecast.Components=plan.Basis'*remaining;
            forecast.QueueIndex=1;
            forecast.OriginalEpoch=plan.Epoch;
            forecast.EffectiveEpoch=max(plan.Epoch,snapshot.State.t);
            if plan.Epoch<snapshot.State.t
                forecast.Position=snapshot.State.r(:);
                forecast.PreVelocity=snapshot.State.v(:);
            end
        end

        function result=solvePlan(obj,snapshot)
            if isempty(obj.Request), error('msp:AutopilotUnavailable','当前没有待计算的自动机动。'); end
            result=msp.MissionAutopilot.computePlan(snapshot,obj.Request);
            obj.acceptPlan(snapshot,result);
        end

        function accepted=acceptPlan(obj,snapshot,result)
            accepted=false;
            if ~obj.Active || isempty(obj.Request) || ~isstruct(result) || ~isscalar(result) || ...
                    ~all(isfield(result,{'Token','Kind','Signature','Success','Status'})) || ...
                    result.Token~=obj.Request.Token || result.Kind~=obj.Request.Kind || ...
                    ~isequaln(result.Signature,msp.MissionAutopilot.signature(snapshot))
                return;
            end
            role=obj.Request.Kind; obj.Request=[]; accepted=true;
            if ~result.Success, obj.fail(result.Status); return; end
            if ismember(role,["departure","approach"])
                obj.ArrivalEpoch=result.ArrivalEpoch; obj.ArrivalPosition=result.ArrivalPosition;
                if isfield(result,'ArrivalVelocity'), obj.ArrivalVelocity=result.ArrivalVelocity; end
            end
            if role=="approach"
                obj.record("encounter-"+obj.Sequence,"navigation","交会轨迹确认 · 预计抵近 "+obj.TargetName+"。");
                obj.Phase="approach"; obj.Status="已确认实际交会轨迹，继续接近目标。"; return;
            end
            obj.Plan=result.Plan; obj.Baseline=snapshot.State.engineDeltaV;
            obj.BurnStarted=false; obj.BurnRole=role;
            obj.BurnDuration=obj.burnSeconds(snapshot,norm(obj.Plan.DeltaVelocity));
            if ~isfinite(obj.BurnDuration)
                obj.fail("当前推进配置无法完成自动机动。"); return;
            end
            if isfield(obj.Plan,'EnoughFuel') && ~obj.Plan.EnoughFuel
                obj.fail("当前级推进剂不足以完成已计算的机动。"); return;
            end
            obj.Phase="burn"; obj.Status="自动机动已就绪：对准并等待点火窗口。";
            obj.record("plan-ready-"+obj.Sequence,"planning",sprintf('%s节点就绪 · Δv %.1f m/s · 到达倒计时 %.1f s。', ...
                obj.burnLabel(role),obj.Plan.DeltaVRequired,max(0,obj.Plan.Epoch-snapshot.State.t)));
        end
    end

    methods (Static)
        function result=computePlan(snapshot,request)
            result=struct('Token',request.Token,'Kind',string(request.Kind), ...
                'Signature',msp.MissionAutopilot.signature(snapshot),'Success',false, ...
                'Status',"",'Plan',[],'ArrivalEpoch',NaN,'ArrivalPosition',zeros(3,1), ...
                'ArrivalVelocity',zeros(3,1));
            try
                switch string(request.Kind)
                    case "departure"
                        candidate=msp.TransferPlanner.generate(snapshot,request.TargetId,request.PeriapsisAltitude);
                        if ~candidate.Success, result.Status=candidate.Status; return; end
                        result.Plan=candidate.Plan; result.ArrivalEpoch=candidate.ArrivalEpoch;
                        result.ArrivalPosition=candidate.Encounter.Closest.Position;
                        result.ArrivalVelocity=candidate.Encounter.Closest.Velocity;
                    case "correction"
                        result.Plan=msp.MissionAutopilot.correction(snapshot,request);
                    case "approach"
                        encounter=msp.EncounterPredictor.analyze(snapshot,request.TargetId,[],43200);
                        if ~encounter.HasEncounter || ~encounter.Closest.IsPeriapsis
                            result.Status="当前实际轨迹没有目标交会，请先建立停泊轨道或规划转移。"; return;
                        end
                        result.ArrivalEpoch=encounter.Closest.Time;
                        result.ArrivalPosition=encounter.Closest.Position;
                        result.ArrivalVelocity=encounter.Closest.Velocity;
                    case "capture"
                        encounter=msp.EncounterPredictor.analyze(snapshot,request.TargetId,[],21600);
                        if ~encounter.Capture.Usable || ~encounter.Closest.IsPeriapsis || ...
                                encounter.Closest.Time<=snapshot.State.t
                            result.Status="当前交会没有可用的未来捕获近点。"; return;
                        end
                        delay=encounter.Closest.Time-snapshot.State.t;
                        reference=msp.ManeuverPlanner.create(snapshot,delay,zeros(3,1));
                        result.Plan=msp.ManeuverPlanner.create(snapshot,delay, ...
                            reference.Basis'*encounter.Capture.DeltaVelocity);
                    otherwise
                        error('msp:InvalidAutopilot','未知自动机动规划类型。');
                end
                result.Success=true; result.Status="自动机动计算完成。";
            catch exception
                result.Status=string(exception.message);
            end
        end
    end

    methods (Access=private)
        function out=output(obj)
            out=struct('Active',obj.Active,'Completed',obj.Completed,'Failed',obj.Failed, ...
                'Phase',obj.Phase,'Status',obj.Status, ...
                'Controls',struct('sas',"hold",'throttle',0,'targetDirection',zeros(3,1)), ...
                'Actions',strings(0,1),'Warp',1,'MaxStepSeconds',.2,'Coast',false, ...
                'NeedsPlan',~isempty(obj.Request),'Request',obj.Request,'Plan',obj.Plan, ...
                'RemainingDV',NaN,'RemainingVector',zeros(3,1),'TimeToNode',NaN);
            if ~isempty(obj.Request), out.Warp=0; out.MaxStepSeconds=0; end
        end

        function afterAscent(obj,snapshot)
            obj.record("parking-orbit","navigation","停泊轨道确认 · 近地点已避开大气与地表。");
            if string(obj.Mission.Strategy)=="orbit_return"
                obj.Phase="return-align";
            elseif obj.TargetId==msp.ReferenceFrame.homeId(snapshot.World)
                if string(obj.Mission.Strategy)=="land_body", obj.prepareUpperStage(snapshot,"landing");
                else, obj.finish(); end
            else
                obj.prepareUpperStage(snapshot,"departure");
            end
        end

        function prepareUpperStage(obj,snapshot,next)
            if snapshot.State.stage==1
                obj.AfterStagePhase=next; obj.Phase="prepare-upper";
            elseif next=="landing"
                obj.Phase="landing";
            else
                obj.askPlan(next);
            end
        end

        function askPlan(obj,kind)
            obj.Sequence=obj.Sequence+1;
            obj.Request=struct('Kind',string(kind),'Token',obj.Sequence,'TargetId',obj.TargetId, ...
                'PeriapsisAltitude',obj.TargetAltitude,'ArrivalEpoch',obj.ArrivalEpoch, ...
                'TargetPosition',obj.ArrivalPosition,'TargetVelocity',obj.ArrivalVelocity, ...
                'LongTransfer',obj.LongTransfer);
            obj.Phase="planning"; obj.Status="正在计算自动机动…"; obj.Plan=[];
            obj.record("planning-"+obj.Sequence,"planning","开始计算"+obj.burnLabel(kind)+" · 数值传播与交会校验。");
        end

        function [controls,actions,warp,maximum]=burnControls(obj,snapshot,dt)
            s=snapshot.State; controls=struct('sas',"hold",'throttle',0,'targetDirection',zeros(3,1));
            actions=strings(0,1); warp=1; maximum=.1;
            if s.stage~=obj.Plan.SourceStage
                obj.fail("航天器已分级，自动机动需要重新规划。"); return;
            end
            remaining=obj.Plan.DeltaVelocity-(s.engineDeltaV-obj.Baseline);
            amount=norm(remaining); tolerance=max(1e-6,min(.12,.003*obj.Plan.DeltaVRequired));
            if amount<=tolerance
                if obj.BurnRole=="departure"
                    message="转移注入完成 · 进入转移滑行，准备中途轨迹校正。";
                elseif obj.BurnRole=="correction"
                    message="中途修正关机 · 继续接近 "+obj.TargetName+"。";
                else
                    message="捕获制动关机 · 检查目标相对轨道。";
                end
                obj.record("cutoff-"+obj.Sequence,"burn",message);
                obj.LastBurnEnd=s.t; obj.Plan=[]; obj.BurnStarted=false;
                if obj.BurnRole=="departure"
                    obj.Phase="correction-wait";
                elseif obj.BurnRole=="correction"
                    obj.Phase="approach";
                elseif string(obj.Mission.Strategy)=="land_body"
                    obj.Phase="landing";
                elseif obj.boundOrbit(snapshot,obj.TargetId)
                    obj.finish();
                else
                    obj.Phase="approach";
                end
                obj.Status="自动机动完成，检查实际飞行轨迹。"; return;
            end
            obj.requirePropulsion(snapshot);
            if ~obj.Active, return; end
            controls.sas="maneuver"; controls.targetDirection=remaining/amount;
            alignment=obj.alignment(s.q,remaining);
            ignition=obj.Plan.Epoch-.5*obj.BurnDuration;
            waiting=ignition-s.t;
            if ~obj.BurnStarted && waiting>0
                obj.Status="自动机动：对准并等待点火。";
                if waiting>45
                    warp=100; maximum=min(5,waiting-30);
                elseif waiting>5
                    warp=5; maximum=min(.5,waiting);
                else
                    maximum=min(.1,waiting);
                end
                return;
            end
            obj.Status="自动机动：有限推力燃烧。";
            if alignment<=5
                obj.record("ignition-"+obj.Sequence,"burn",obj.burnLabel(obj.BurnRole)+"点火指令 · 姿态对准，开始有限推力机动。");
                obj.BurnStarted=true;
                thrusts=[snapshot.Craft.Thrust1 snapshot.Craft.Thrust2];
                acceleration=thrusts(s.stage)/snapshot.Telemetry.mass;
                controls.throttle=min(1,amount/(acceleration*max(.35,min(.5,dt))));
                actions=obj.ignition(s);
            end
            if ~obj.BurnStarted && s.t>obj.Plan.Epoch+max(60,obj.BurnDuration)
                obj.fail("未能及时完成姿态对准，请检查执行器并重新规划。");
            end
        end

        function requirePropulsion(obj,snapshot)
            s=snapshot.State;
            thrusts=[snapshot.Craft.Thrust1 snapshot.Craft.Thrust2];
            if s.stage>2 || s.fuel(min(2,s.stage))<=1e-8 || thrusts(min(2,s.stage))<=0
                obj.fail("没有可用的主推进力，自动执行已停止。");
            end
        end

        function finish(obj)
            obj.record("complete","complete","自动飞行目标已达到 · 关机并交还控制。");
            obj.Active=false; obj.Completed=true; obj.Failed=false;
            obj.Phase="complete"; obj.Status="自动飞行目标已达到。"; obj.Request=[]; obj.Plan=[];
        end

        function fail(obj,reason)
            obj.record("failed","warning","自动执行终止 · "+string(reason));
            obj.Active=false; obj.Completed=false; obj.Failed=true;
            obj.Phase="failed"; obj.Status=string(reason); obj.Request=[]; obj.Plan=[];
        end

        function out=fairingCommand(obj,out,snapshot)
            s=snapshot.State; t=snapshot.Telemetry;
            if ~obj.Active || string(s.phase)~="flight" || ...
                    ~msp.PayloadFairing.attached(snapshot.Craft,s) || ...
                    t.environmentAltitude<=max(100,t.environmentAtmosphereHeight) || ...
                    t.dynamicPressure>=100
                return;
            end
            % Keep the current flight controls. A pending prediction waits
            % one real hardware step so its mass signature includes shedding.
            out.Actions=["fairing";out.Actions(:)];
            if out.NeedsPlan
                out.NeedsPlan=false; out.Request=[]; out.Warp=1; out.MaxStepSeconds=.05;
            end
        end

        function record(obj,key,kind,message)
            % Events are latched, not sampled status text. Bound the journal
            % so HUD refresh cost is independent of flight duration.
            key=string(key);
            if any(obj.LogKeys==key), return; end
            obj.LogKeys(end+1)=key;
            obj.Log(end+1)=struct('Time',obj.LastTime,'Kind',string(kind),'Message',string(message));
            if numel(obj.Log)>200
                obj.Log=obj.Log(end-199:end); obj.LogKeys=obj.LogKeys(end-199:end);
            end
        end

        function label=burnLabel(obj,role)
            switch string(role)
                case "departure", label="转移注入";
                case "correction", label="中途修正";
                case "approach", label="目标交会";
                case "capture"
                    label="轨道捕获制动";
                    if contains(obj.TargetName,"月"), label="近月制动"; end
                otherwise, label="轨道机动";
            end
        end

        function observeFlight(obj,snapshot)
            s=snapshot.State; t=snapshot.Telemetry; before=obj.ObservedState;
            obj.ObservedState=s;
            if isempty(before), return; end
            if string(s.phase)=="flight" && string(before.phase)=="pad"
                obj.record("liftoff","hardware","离架确认 · 航天器离开发射台。");
            end
            if s.stage~=before.stage
                if s.stage==2, message="一级分离确认 · 进入上面级构型。";
                else, message="返回舱分离确认 · 进入无动力返回。"; end
                obj.record("stage-"+s.stage,"hardware",message);
            end
            for k=1:min(numel(s.engineIgnited),numel(before.engineIgnited))
                if s.engineIgnited(k) && ~before.engineIgnited(k)
                    obj.record("engine-"+k,"hardware",sprintf('第 %d 级发动机点火确认。',k));
                end
            end
            if isfield(s,'fairingJettisoned') && s.fairingJettisoned && ~before.fairingJettisoned
                obj.record("fairing","hardware","整流罩抛离确认 · 载荷进入外露构型。");
            end
            if s.chute && ~before.chute
                obj.record("chute","hardware","降落伞展开确认 · 监视伞降速度。");
            end
            if obj.Phase=="ascent" && string(s.sas)=="ascent"
                if t.altitude>1500 && t.pitchDeg<88
                    obj.record("pitch-program","guidance","程序转弯 · 逐步压低俯仰，建立水平速度。");
                end
                if string(s.guidancePhase)=="coast"
                    obj.record("ascent-coast","guidance","上升段关机滑行 · 接近远地点圆化窗口。");
                elseif string(s.guidancePhase)=="circularize"
                    obj.record("circularize","guidance","远地点圆化引导 · 增加切向速度，抬升近地点。");
                end
            end
            if string(s.referenceBodyId)~=string(before.referenceBodyId)
                ref=msp.ReferenceFrame.describe(snapshot.World,s.t,s.r,s.v,string(s.referenceBodyId));
                obj.record("reference-"+string(s.referenceBodyId),"navigation", ...
                    "参考天体切换 · "+string(ref.World.Name)+" 引力范围。");
            end
            if s.phase=="flight" && t.environmentAtmosphereHeight>0 && ...
                    t.environmentAltitude<t.environmentAtmosphereHeight && ...
                    ismember(obj.Phase,["return-coast","return-separate"])
                obj.record("reentry","navigation","再入大气 · 监视动压与减速，等待开伞窗口。");
            end
            if s.phase=="landed"
                obj.record("touchdown","navigation",sprintf('接地确认 · 接触速度 %.2f m/s。',s.impactSpeed));
            end
        end
    end

    methods (Static,Access=private)
        function plan=correction(snapshot,request)
            delay=20; duration=request.ArrivalEpoch-snapshot.State.t-delay;
            if duration<60, error('msp:AutopilotUnavailable','距交会过近，无法安排中途修正。'); end
            settings=struct('Samples',2,'MaxStep',min(600,max(60,duration/500)), ...
                'RelTol',1e-9,'Boundary',"none");
            coast=msp.TrajectoryPredictor.propagate(snapshot.World,snapshot.State.t, ...
                snapshot.State.r,snapshot.State.v,delay,settings);
            time=coast.EndTime; position=coast.EndPosition; velocity=coast.EndVelocity;
            initialVelocity=velocity;
            if isfield(request,'TargetVelocity') && (duration>86400 || ...
                    (isfield(request,'LongTransfer') && request.LongTransfer))
                velocity=msp.TransferPlanner.retarget(snapshot.World,time,position,velocity, ...
                    request.ArrivalEpoch,request.TargetPosition,request.TargetVelocity);
            else
                success=false;
                for iteration=1:7
                    trace=msp.TrajectoryPredictor.propagate(snapshot.World,time,position,velocity,duration,settings);
                    residual=trace.EndPosition-request.TargetPosition;
                    if norm(residual)<100, success=true; break; end
                    sensitivity=zeros(3); perturbation=.1;
                    for axis=1:3
                        trialVelocity=velocity; trialVelocity(axis)=trialVelocity(axis)+perturbation;
                        trial=msp.TrajectoryPredictor.propagate(snapshot.World,time,position,trialVelocity,duration,settings);
                        sensitivity(:,axis)=(trial.EndPosition-trace.EndPosition)/perturbation;
                    end
                    if rcond(sensitivity)<1e-10, break; end
                    change=-(sensitivity\residual);
                    if norm(change)>100, change=change*(100/norm(change)); end
                    velocity=velocity+change;
                end
                if ~success, error('msp:AutopilotUnavailable','中途校正未收敛，请检查实际转移轨迹。'); end
            end
            delta=velocity-initialVelocity;
            reference=msp.ManeuverPlanner.create(snapshot,delay,zeros(3,1));
            plan=msp.ManeuverPlanner.create(snapshot,delay,reference.Basis'*delta);
        end

        function angle=alignment(q,direction)
            q=q(:)/norm(q); direction=direction(:)/max(norm(direction),eps);
            nose=[2*(q(2)*q(4)+q(1)*q(3));2*(q(3)*q(4)-q(1)*q(2));1-2*(q(2)^2+q(3)^2)];
            angle=acosd(max(-1,min(1,dot(nose,direction))));
        end

        function seconds=burnSeconds(snapshot,delta)
            s=snapshot.State; c=snapshot.Craft; seconds=Inf;
            if delta<=1e-8, seconds=0; return; end
            if s.stage>2, return; end
            thrusts=[c.Thrust1 c.Thrust2]; impulses=[c.Isp1 c.Isp2];
            if thrusts(s.stage)<=0 || s.fuel(s.stage)<=0, return; end
            exhaust=9.80665*impulses(s.stage);
            fuel=-snapshot.Telemetry.mass*expm1(-delta/exhaust);
            seconds=fuel*exhaust/thrusts(s.stage);
        end

        function yes=boundOrbit(snapshot,target)
            reference=msp.ReferenceFrame.describe(snapshot.World,snapshot.State.t, ...
                snapshot.State.r,snapshot.State.v,target);
            orbit=msp.ManeuverPlanner.elements(reference.Position,reference.Velocity, ...
                reference.World.Mu,reference.World.Radius);
            region=msp.ReferenceFrame.regions(snapshot.World,snapshot.State.t);
            sphere=region(string({region.Id})==target).Radius;
            yes=string(snapshot.State.phase)=="flight" && isfinite(orbit.Apoapsis) && ...
                orbit.Periapsis>reference.World.AtmosphereHeight+max(1000,.004*reference.World.Radius) && ...
                orbit.Apoapsis+reference.World.Radius<.9*sphere;
        end

        function inside=insideTarget(snapshot,target)
            regions=msp.ReferenceFrame.regions(snapshot.World,snapshot.State.t);
            region=regions(string({regions.Id})==target);
            inside=norm(snapshot.State.r-region.Center)<=region.Radius;
        end

        function actions=ignition(state)
            actions=strings(0,1);
            if state.stage<=2 && ~state.engineIgnited(state.stage), actions="ignite"; end
        end

        function value=signature(snapshot)
            s=snapshot.State;
            fairing=false;
            if isfield(s,'fairingJettisoned'), fairing=s.fairingJettisoned; end
            value=struct('World',snapshot.World,'Craft',snapshot.Craft,'Time',s.t, ...
                'Position',s.r,'Velocity',s.v,'Stage',s.stage,'Fuel',s.fuel, ...
                'Phase',s.phase,'EngineIgnited',s.engineIgnited,'EngineDeltaV',s.engineDeltaV, ...
                'FairingJettisoned',fairing);
        end
    end
end
