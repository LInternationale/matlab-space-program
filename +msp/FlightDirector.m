classdef FlightDirector
    %FLIGHTDIRECTOR Read-only mission brief and command availability.
    % describe(snapshot) never advances physics or grants achievements.
    % Phase/Title/Objective/Hint/ProgressText/PrimaryAction/PrimaryLabel are
    % scalar strings. ProgressStages/ProgressStates are four-element rows;
    % states are pending/current/done/skipped. Allowed and Reasons contain
    % Launch/Pause/Stage/Chute/Throttle/Configure. Preflight uses full-thrust
    % launch TWR, not the instantaneous (possibly zero) engine telemetry.
    % Preflight.Ready is advisory; low TWR never disables the ignition command.
    % Progress is observed history, not a sequence of operation unlocks.
    % Result.Details and Preflight.Checks are string columns for text areas.
    methods (Static)
        function brief = describe(snapshot)
            s = snapshot.State; w = snapshot.World;
            c = snapshot.Craft; t = snapshot.Telemetry;
            terminal = any(s.phase == ["landed","crashed"]);
            practice = s.scenario ~= "pad";
            preflight = msp.FlightDirector.preflight(snapshot);
            [allowed,reasons] = msp.FlightDirector.commands(snapshot);
            brief = struct('Phase',"prepare",'Title',"发射准备", ...
                'Objective',"把返回舱送入稳定轨道，再安全带回地面。", ...
                'Hint',"先检查火箭，再选择手动驾驶或入轨辅助。", ...
                'ProgressStages',["发射","入轨","返回","回收"], ...
                'ProgressStates',["current","pending","pending","pending"], ...
                'ProgressText',"",'IsPractice',practice,'IsTerminal',terminal, ...
                'Allowed',allowed,'Reasons',reasons,'PrimaryAction',"launch", ...
                'PrimaryLabel',"点火起飞",'Preflight',preflight, ...
                'Result',struct('Outcome',"",'Title',"",'Details',strings(0,1),'RetryHint',""));

            homeAp=t.apoapsis; homePe=t.periapsis; homeVertical=t.verticalSpeed;
            if isfield(t,'homeApoapsis')
                homeAp=t.homeApoapsis; homePe=t.homePeriapsis; homeVertical=t.homeVerticalSpeed;
            end
            isHome=true;
            if isfield(s,'referenceBodyId')
                isHome=s.referenceBodyId==msp.ReferenceFrame.homeId(w);
            end
            safeOrbit = isfinite(homeAp) && homePe>w.AtmosphereHeight+1000;
            unbound = isinf(homeAp) && homeAp>0;
            descending = homeVertical < -1;
            atmosphereIntercept = homePe<w.AtmosphereHeight;
            inReturnTrajectory = descending && atmosphereIntercept;
            separationAltitude = min(5000,.2*w.AtmosphereHeight);
            if terminal
                brief.Result = msp.FlightDirector.result(snapshot,practice);
                brief.Phase = "complete";
                if s.phase=="crashed", brief.Phase="failed"; end
                brief.Title = brief.Result.Title;
                brief.Objective = brief.Result.Details(1);
                brief.Hint = brief.Result.RetryHint;
                brief.PrimaryAction = "reset";
                brief.PrimaryLabel = "返回整备 / 再飞一次";
            elseif s.phase=="pad"
                if s.launched
                    brief.Phase = "launch"; brief.Title = "发动机已点火";
                    brief.Objective = "建立足够的向上推力，离开发射台。";
                    brief.PrimaryAction = "none"; brief.PrimaryLabel = "等待离架";
                    if t.twr<=1
                        brief.Hint = "当前推重比不足 1；检查油门与剩余燃料，必要时重新整备。";
                    else
                        brief.Hint = "保持机头向上，离架后再逐步转弯。";
                    end
                elseif ~preflight.Ready
                    brief.Objective = "可以继续点火试飞，也可以返回整备调整设计。";
                    brief.Hint = preflight.Checks(1);
                end
            elseif s.chute
                brief.Phase = "landing"; brief.Title = "降落伞已展开";
                surface = msp.FlightDirector.surfaceLabel(snapshot);
                brief.Objective = "当前下方为"+surface+"；安全接触速度不超过 9 m/s。";
                brief.Hint = "伞绳拉力会扶正返回舱；姿态保持可能与它对抗，可切换手动驾驶观察自由伞降。";
                brief.PrimaryAction = "none"; brief.PrimaryLabel = "等待安全接地";
                if t.verticalSpeed < -1, brief.Title="伞降回收"; end
            elseif ~isHome
                reference=msp.ReferenceFrame.navigation(snapshot);
                brief.Phase="encounter"; brief.Title=reference.Name+" · 交会飞行";
                brief.Objective="导航球与轨道读数已切换到"+reference.Name+"；可以飞越、变轨或尝试着陆。";
                brief.Hint="观察近地点和相对速度；逆行点火可以降低相对轨道能量。";
                brief.PrimaryAction="none"; brief.PrimaryLabel="自由探索";
                if isfinite(t.apoapsis) && t.periapsis>reference.World.AtmosphereHeight
                    brief.Title=reference.Name+" · 在轨飞行";
                elseif isinf(t.apoapsis) && t.verticalSpeed<0
                    brief.Title=reference.Name+" · 接近";
                elseif isinf(t.apoapsis) && t.verticalSpeed>0
                    brief.Title=reference.Name+" · 飞离";
                end
                if reference.World.AtmosphereHeight==0
                    brief.Hint="此天体没有大气；若尝试着陆，需要保留发动机并进行动力减速。";
                elseif allowed.Chute
                    brief.Hint="已进入开伞窗口；按 C 或点击开伞。";
                    brief.PrimaryAction="chute"; brief.PrimaryLabel="展开降落伞";
                end
            elseif safeOrbit
                brief.Phase = "orbit"; brief.Title = "在轨飞行";
                brief.Objective = "当前轨道已越过大气层；可以继续在轨飞行、改变轨道或安排返回。";
                brief.Hint = "若准备返回，可选择逆行保持并点火降低近地点；完成脱轨前保留二级。";
                brief.PrimaryAction = "none"; brief.PrimaryLabel = "自由在轨飞行";
                if s.stage==3
                    brief.Objective = "返回舱仍在轨道上，当前没有主发动机可用于脱轨。";
                    brief.Hint = "下次先用二级逆行点火降低近地点，再分离返回舱。";
                elseif w.AtmosphereHeight==0
                    brief.Hint = "此天体没有大气；若准备返回，需要保留发动机和燃料进行动力下降。";
                end
            elseif unbound
                brief.Phase = "escape"; brief.Title = "逃逸航线";
                brief.Objective = "当前轨迹不是闭合轨道，飞行器将远离天体。";
                brief.Hint = "可以继续远航；若想留下，需要消耗燃料降低轨道能量。";
                brief.PrimaryAction = "none"; brief.PrimaryLabel = "自由飞行";
                if descending
                    brief.Phase="approach"; brief.Title="双曲线接近";
                    brief.Objective="飞行器正在接近天体，但当前轨迹不会形成闭合轨道。";
                    brief.Hint="观察近地点和大气边界；可通过减速争取轨道捕获。";
                end
                if s.stage==3
                    brief.Hint="当前为无主发动机的返回舱；姿态控制不能提供轨道减速。";
                end
            elseif s.stage==3
                brief.PrimaryAction = "none"; brief.PrimaryLabel = "观察飞行轨迹";
                brief.Phase = "coast"; brief.Title = "返回舱滑行";
                brief.Objective = "返回舱正在沿当前轨迹滑行，可以调整姿态并观察飞行轨迹。";
                brief.Hint = "可以调整姿态并观察轨迹；留意空速、动压和开伞窗口。";
                if t.verticalSpeed>1
                    brief.Title="返回舱上行滑行";
                elseif inReturnTrajectory
                    brief.Phase="return"; brief.Title="返回舱下降";
                    brief.Objective="飞行器正在下降；观察空速和动压，选择开伞时机。";
                    brief.Hint=reasons.Chute;
                    if allowed.Chute
                        brief.Hint="已进入开伞窗口；按 C 或点击开伞。";
                        brief.PrimaryAction="chute"; brief.PrimaryLabel="展开降落伞";
                    end
                end
                if w.AtmosphereHeight==0
                    brief.Hint="此天体没有大气，降落伞无法减速；返回舱也没有主发动机。";
                end
            elseif inReturnTrajectory
                brief.Phase = "return"; brief.Title = "下降飞行";
                brief.Objective = "当前轨迹将进入大气或地表；可以继续变轨，也可以尝试回收。";
                brief.Hint = string(sprintf('建议近地点不高于 %.1f km；当前 %.1f km。', ...
                    separationAltitude/1000,t.periapsis/1000));
                brief.PrimaryAction = "none"; brief.PrimaryLabel = "自由控制下降";
                if s.stage==2 && ~msp.StackStages.hasCapsule(c)
                    brief.Hint="保留着陆器，观察垂直速度，用发动机减速接地。";
                elseif t.periapsis<=separationAltitude && s.stage==2
                    brief.Hint = "若准备回收，可以关闭油门并分离返回舱；分离后将失去二级发动机。";
                    brief.PrimaryAction = "stage"; brief.PrimaryLabel = "分离返回舱";
                end
            else
                brief.Phase = "ascent"; brief.Title = "上升与入轨";
                brief.Objective = string(sprintf('让近地点高于 %.1f km，建立不穿过大气层的轨道。', ...
                    (w.AtmosphereHeight+1000)/1000));
                brief.Hint = "逐步向东转弯，积累水平速度；用 M 查看轨道和远近地点。";
                brief.PrimaryAction = "none"; brief.PrimaryLabel = "驾驶火箭入轨";
                if t.thrust<=0
                    brief.Phase="coast"; brief.Title="弹道滑行";
                    brief.Objective="当前没有主发动机推力；观察远近地点，选择下一次点火时机。";
                    brief.Hint="滑行时仍可调整姿态；是否继续点火、变轨或返回由你决定。";
                elseif t.verticalSpeed<=1
                    brief.Phase="powered"; brief.Title="动力飞行";
                end
                if s.stage==1 && s.fuel(1)<=max(1,.03*c.Fuel1)
                    brief.Hint = "一级燃料接近耗尽；分离一级后，增加油门让二级继续加速。";
                    brief.PrimaryAction = "stage"; brief.PrimaryLabel = "分离一级";
                elseif s.stage==2 && s.fuel(2)<=1e-9 && ~msp.StackStages.hasCapsule(c)
                    brief.Hint="着陆器燃料已耗尽，无法继续动力减速。";
                elseif s.stage==2 && s.fuel(2)<=1e-9
                    brief.Hint = "二级燃料已耗尽；若轨迹会进入大气，可分离返回舱尝试回收。";
                elseif s.stage==1 && t.altitude<500
                    brief.Hint = "先保持机头向上离架；高度增加后再缓慢向东转弯。";
                end
            end

            if s.phase=="flight" && s.stage==2 && ~s.engineIgnited(2)
                brief.Hint="一级已分离，二级发动机尚未点火；按 Space 激活，再用油门控制推力。";
                brief.PrimaryAction="ignite"; brief.PrimaryLabel="点火二级";
            end

            progress = ["pending","pending","pending","pending"];
            if practice
                progress(1)="skipped";
            elseif s.phase=="pad"
                progress(1)="current";
            else
                progress(1)="done";
            end
            if s.scenario=="return", progress(2)="skipped";
            elseif s.orbitAchieved, progress(2)="done";
            elseif s.phase=="flight" && any(brief.Phase==["ascent","orbit"])
                progress(2)="current";
            end
            if s.phase=="landed" && isHome
                progress(3:4)="done";
            elseif s.chute && isHome
                progress(3)="done"; progress(4)="current";
            elseif brief.Phase=="return"
                progress(3)="current";
            end
            brief.ProgressStates = progress;
            labels = strings(1,4);
            for k = 1:4
                switch progress(k)
                    case "done", suffix="完成";
                    case "current", suffix="当前";
                    case "skipped", suffix="练习跳过";
                    otherwise, suffix="待完成";
                end
                labels(k)=brief.ProgressStages(k)+" · "+suffix;
            end
            brief.ProgressText = strjoin(labels,"  →  ");
            if practice && ~terminal, brief.Title="练习 · "+brief.Title; end
        end
    end

    methods (Static,Access=private)
        function p = preflight(snapshot)
            c=snapshot.Craft; w=snapshot.World; t=snapshot.Telemetry;
            mass=c.PayloadMass+c.Dry1+c.Dry2+c.Fuel1+c.Fuel2+c.RCSFuel+ ...
                msp.PayloadFairing.mass(c,snapshot.State);
            thrust=c.Thrust1; fuel=c.Fuel1;
            if isfield(c,'StackStages')
                mass=t.mass; thrust=0; fuel=0;
                if ~isempty(c.StackStages)
                    thrust=c.StackStages(1).Thrust; fuel=c.StackStages(1).Fuel;
                end
            end
            twr=thrust/(mass*w.Mu/w.Radius^2);
            ready=fuel>1e-9 && twr>1;
            checks=strings(0,1);
            if fuel<=1e-9
                checks(end+1)="起飞风险：一级没有燃料，点火指令不会产生推力。";
            elseif twr<=1
                checks(end+1)=string(sprintf('起飞风险：当前满油门推重比 %.2f，不足以立刻离架。',twr));
            else
                checks(end+1)=string(sprintf('可起飞：满油门推重比 %.2f。',twr));
            end
            if isfield(c,'StackStages')
                checks(end+1)=sprintf('轴向装配 · %d 个推进或分离段。',numel(c.StackStages));
            elseif c.Fuel2<=1e-9 || c.Thrust2<=0
                checks(end+1)="二级无法提供推进，请检查二级燃料与发动机。";
            else
                checks(end+1)=string(sprintf('双级配置：一级 %.0f kg，二级 %.0f kg 燃料。',c.Fuel1,c.Fuel2));
            end
            checks(end+1)="Δv 为理想真空预算；实际飞行还需承担重力和阻力损失，并保留返回燃料。";
            if w.AtmosphereHeight==0
                checks(end+1)="此天体没有大气：降落伞不能帮助回收。";
            end
            p=struct('Ready',ready,'Mass',mass,'TWR',twr,'DeltaV',t.deltaV, ...
                'CircularSpeed',sqrt(w.Mu/(w.Radius+w.TargetAltitude)),'Checks',checks(:));
        end

        function [a,r] = commands(snapshot)
            s=snapshot.State; w=snapshot.World; t=snapshot.Telemetry;
            altitude=t.altitude; atmosphereHeight=w.AtmosphereHeight;
            surfaceSpeed=t.surfaceSpeed;
            if isfield(t,'environmentAltitude')
                altitude=t.environmentAltitude; atmosphereHeight=t.environmentAtmosphereHeight;
            end
            if isfield(t,'environmentSurfaceSpeed'), surfaceSpeed=t.environmentSurfaceSpeed; end
            terminal=any(s.phase==["landed","crashed"]);
            a=struct('Launch',s.phase=="pad" && ~s.launched, ...
                'Pause',~terminal && s.launched, ...
                'Stage',s.phase=="flight" && s.launched && s.stage<3, ...
                'Chute',s.phase=="flight" && s.stage==3 && ~s.chute && ~s.chuteCut && ...
                    altitude<=8000 && surfaceSpeed<=450 && ...
                    t.dynamicPressure<=20000 && atmosphereHeight>0, ...
                'Throttle',~terminal && s.stage<3, ...
                'Configure',s.phase=="pad" && ~s.launched);
            r=struct('Launch',"",'Pause',"",'Stage',"",'Chute',"",'Throttle',"",'Configure',"");
            if ~a.Launch
                r.Launch="本次飞行已开始；可暂停或返回整备。";
            end
            if ~a.Pause, r.Pause="点火后才能暂停飞行。"; end
            if ~a.Stage
                if s.stage==3, r.Stage="已是返回舱，没有可分离的后续级。";
                else, r.Stage="离开发射台后才能分级。"; end
            end
            if ~a.Chute
                if s.chuteCut
                    r.Chute="降落伞已切断，无法在本次飞行中重新展开。";
                elseif s.chute
                    r.Chute="降落伞已展开。";
                elseif ~msp.StackStages.hasCapsule(snapshot.Craft)
                    r.Chute="当前着陆器使用发动机减速接地。";
                elseif s.stage~=3
                    r.Chute="降落伞安装在返回舱上，分离后可使用。";
                elseif s.phase~="flight"
                    r.Chute="降落伞仅用于飞行中的返回舱。";
                elseif atmosphereHeight==0
                    r.Chute="此天体没有大气，无法使用降落伞。";
                elseif altitude>8000
                    r.Chute="等待下降到 8 km 以下再开伞。";
                elseif surfaceSpeed>450
                    r.Chute="等待空速降到 450 m/s 以下再开伞。";
                else
                    r.Chute="等待动压降到 20 kPa 以下再开伞。";
                end
            end
            if ~a.Throttle, r.Throttle="当前没有可用的主发动机。"; end
            if ~a.Configure, r.Configure="飞行中的火箭配置已锁定；返回整备后可修改。"; end
            if terminal
                names=fieldnames(a);
                for k=1:numel(names)
                    a.(names{k})=false;
                    r.(names{k})="飞行已结束，请返回整备开始新任务。";
                end
                r.Configure="返回整备后可修改配置。";
            end
        end

        function result = result(snapshot,practice)
            s=snapshot.State; t=snapshot.Telemetry;
            foreignLanding=msp.GravityModel.isNBody(snapshot.World) && ...
                isfield(s,'contactBodyId') && s.contactBodyId~="" && s.contactBodyId~=snapshot.World.BodyId;
            if s.phase=="crashed"
                outcome="failed"; title="飞行结束 · 回收失败";
                if t.impactSpeed>9
                    summary="接地速度超过安全范围，飞行器在撞击中损毁。";
                    retry="重试时先降低返回速度，在允许窗口内开伞；不要过早丢弃脱轨发动机。";
                else
                    summary="接地速度较低，但接地姿态不满足安全着陆条件。";
                    retry="保持机头朝上，或在接地前展开降落伞。";
                end
            elseif foreignLanding
                outcome="exploration"; title="探索完成 · 异星着陆";
                summary="飞行器已在另一颗天体上安全接地。";
                retry="可以返回整备，继续规划下一段旅程。";
            elseif s.orbitAchieved && ~practice
                outcome="success"; title="任务完成 · 入轨并安全回收";
                summary="你从发射台出发，建立稳定轨道，并把返回舱安全带回了地面。";
                retry="可以返回整备，调整载荷或燃料，再挑战一次。";
            else
                outcome="partial"; title="已安全回收 · 入轨目标未完成";
                summary="返回舱已安全接地，本次飞行未完成从发射台出发的完整入轨任务。";
                retry="下次保留更多水平速度，让近地点越过大气层后再安排返回。";
            end
            if ~msp.StackStages.hasCapsule(snapshot.Craft)
                summary=replace(summary,"返回舱","着陆器");
                if s.phase=="crashed", retry="查看着陆模式的制动余量，提前减速并保持支腿朝下。"; end
            end
            if practice && ~foreignLanding
                if s.phase=="crashed"
                    outcome="practice_failed"; title="练习结束 · 回收失败";
                else
                    outcome="practice_complete"; title="练习完成 · 安全回收";
                    summary="已完成当前练习场景的回收；可以返回发射台挑战完整任务。";
                    retry="返回整备，从发射开始完成入轨与回收。";
                end
            end
            orbit="未达成";
            if s.orbitAchieved, orbit="已达成"; end
            if s.scenario=="return", orbit="返回练习未包含入轨阶段"; end
            details=[summary;string(sprintf('飞行时间  %.1f s',s.t)); ...
                string(sprintf('最高高度  %.2f km',s.maxAltitude/1000)); ...
                string(sprintf('接触速度  %.2f m/s · ',s.impactSpeed))+ ...
                    msp.FlightDirector.surfaceLabel(snapshot); ...
                "稳定轨道  "+orbit];
            result=struct('Outcome',outcome,'Title',title,'Details',details,'RetryHint',retry);
        end

        function label = surfaceLabel(snapshot)
            if msp.GravityModel.isNBody(snapshot.World)
                id="";
                if isfield(snapshot.State,'contactBodyId'), id=snapshot.State.contactBodyId; end
                environment=msp.GravityModel.environment(snapshot.World,snapshot.State.t,snapshot.State.r,id);
                kind=msp.WorldSurface.sample(environment.RelativePosition,environment.World,snapshot.State.t);
            else
                kind = msp.WorldSurface.sample(snapshot.State.r,snapshot.World,snapshot.State.t);
            end
            switch kind
                case "ocean", label="海面";
                case "ice", label="冰原";
                otherwise, label="陆地";
            end
        end
    end
end
