classdef StagingSequence
    %STAGINGSEQUENCE Read the next hardware action from actual flight state.
    % Rows are chronological. A "done" row is no longer part of the active
    % hardware queue; practice starts do not imply a historical achievement.
    % This class does not ignite, separate, deploy, or modify the model.
    methods (Static)
        function seq=draft(parts)
            actions=msp.StagingSequence.fromParts(parts);
            labels=struct('ignite1',"点火一级",'ignite2',"点火二级",'separate1',"分离一级", ...
                'separate2',"分离二级",'fairing',"抛整流罩",'chute',"展开主伞",'cutchute',"切断伞绳");
            if any(ismember(parts,["巡游着陆器","深空着陆器"])), labels.ignite2="点火着陆器"; end
            row=struct('Action',"",'Name',"",'Number',0,'State',"pending",'Reason',"装配草稿");
            rows=repmat(row,1,numel(actions));
            for k=1:numel(actions)
                rows(k).Action=actions(k); rows(k).Name=labels.(actions(k)); rows(k).Number=k;
            end
            seq=struct('Rows',rows,'NextIndex',0,'NextAction',"none",'CanAdvance',false, ...
                'NextLabel',"装配中",'Reason',"按当前连接的部件预览");
        end

        function actions=fromParts(parts)
            actions=strings(1,0);
            for part=fliplr(reshape(string(parts),1,[]))
                switch part
                    case {"主发动机","重型助推级"}, actions(end+1)="ignite1";
                    case "分离环", actions(end+1)="separate1";
                    case {"轨道发动机","转移上面级"}, actions(end+1)="ignite2";
                    case {"巡游着陆器","深空着陆器"}, actions=[actions,"ignite2","fairing"];
                    case "返回舱", actions=[actions,"separate2","chute","cutchute"];
                end
            end
        end

        function sequence = describe(snapshot)
            if isfield(snapshot.Craft,'StackStages'), sequence=msp.StackStages.sequence(snapshot); return; end
            s=snapshot.State;
            names=["点火一级","分离一级","点火二级","分离二级","展开主伞","切断伞绳"];
            actions=["ignite1","separate1","ignite2","separate2","chute","cutchute"];
            ignited=[logical(s.launched);logical(s.launched && s.stage>=2)];
            if isfield(s,'engineIgnited'), ignited=s.engineIgnited; end
            cut=false;
            if isfield(s,'chuteCut'), cut=s.chuteCut; end
            done=[s.launched || s.stage>1,s.stage>1,s.stage>2 || ignited(2), ...
                s.stage>2,s.chute || cut,cut];
            if isfield(snapshot.Craft,'Fairing')
                names=[names(1:3),"抛整流罩",names(4:end)];
                actions=[actions(1:3),"fairing",actions(4:end)];
                shed=s.stage>2 || (isfield(s,'fairingJettisoned') && s.fairingJettisoned);
                done=[done(1:3),shed,done(4:end)];
            end
            if isfield(snapshot.Craft,'AxialParts')
                % Resolve hardware bottom-up. A return capsule has its own
                % release collar and parachute; the lander carries a fairing.
                plan=msp.StagingSequence.fromParts(snapshot.Craft.AxialParts);
                [known,indices]=ismember(plan,actions);
                if all(known)
                    actions=plan; names=names(indices); done=done(indices);
                    if any(string(snapshot.Craft.AxialParts)=="巡游着陆器")
                        names(actions=="ignite2")="点火着陆器";
                    end
                end
            end
            sequence=msp.StagingSequence.hardwareRows(snapshot,names,actions,done);
        end

        function sequence=hardwareRows(snapshot,names,actions,done)
            s=snapshot.State; w=snapshot.World; t=snapshot.Telemetry;
            count=numel(actions); next=find(~done,1);
            if isempty(next), next=count+1; end
            rows=repmat(struct('Name',"",'Action',"",'State',"pending", ...
                'Available',false,'Reason',"",'Number',0),1,count);
            terminal=ismember(string(s.phase),["landed","crashed"]);
            allowed=false; reason="分级队列已结束。";
            if next<=count && ~terminal
                [allowed,reason]=msp.StagingSequence.availability(actions(next),s,w,t);
            elseif terminal
                reason="飞行已结束；重新整备后才能继续分级。";
            end
            for k=1:count
                rows(k).Name=names(k); rows(k).Action=actions(k); rows(k).Number=k;
                if done(k)
                    rows(k).State="done";
                    rows(k).Reason="已越过此级；不能恢复已分离或切断的部件。";
                elseif k==next && ~terminal
                    rows(k).State="current"; rows(k).Available=allowed; rows(k).Reason=reason;
                else
                    rows(k).Reason="后续分级动作。";
                end
            end
            action="none"; label="队列结束";
            if next<=count && ~terminal
                action=actions(next); label=names(next);
            elseif terminal
                label="飞行结束";
            end
            sequence=struct('Rows',rows,'NextAction',action,'NextLabel',label, ...
                'CanAdvance',allowed,'Reason',reason,'NextIndex',next);
        end
    end

    methods (Static,Access=private)
        function [allowed,reason] = availability(action,s,w,t)
            allowed=false; reason="";
            switch action
                case "ignite1"
                    allowed=string(s.phase)=="pad" && ~s.launched;
                    if ~allowed
                        reason="一级点火需要位于发射台。";
                    elseif s.fuel(s.stage)<=0
                        reason="一级燃料为空；仍可尝试点火。";
                    else
                        reason="准备好油门和姿态辅助后点火。";
                    end
                case {"separate1","separate2"}
                    allowed=string(s.phase)=="flight" && s.launched;
                    if ~allowed
                        reason="需要离开发射台后才能分离。";
                    elseif action=="separate1"
                        reason="丢弃一级；二级需在下一次分级时单独点火。";
                    else
                        reason="丢弃二级后只剩返回舱，将失去主发动机。";
                    end
                case "ignite2"
                    allowed=string(s.phase)=="flight" && s.launched;
                    if ~allowed
                        reason="二级需要在飞行中点火。";
                    elseif s.fuel(s.stage)<=0
                        reason="二级燃料为空；点火不会产生推力。";
                    else
                        reason="二级点火后按当前油门产生推力。";
                    end
                case "fairing"
                    allowed=string(s.phase)=="flight" && s.stage<=2;
                    if allowed
                        reason="抛开整流罩，露出着陆器并减轻质量。";
                    else
                        reason="整流罩需要在飞行中抛离。";
                    end
                case "chute"
                    if string(s.phase)~="flight"
                        reason="降落伞只能在飞行中展开。";
                    elseif w.AtmosphereHeight<=0
                        reason="此天体没有大气，无法使用降落伞。";
                    elseif t.altitude>8000
                        reason="等待高度降到 8 km 以下。";
                    elseif t.surfaceSpeed>450
                        reason="等待空速降到 450 m/s 以下。";
                    elseif t.dynamicPressure>20000
                        reason="等待动压降到 20 kPa 以下。";
                    else
                        allowed=true; reason="展开主降落伞；之后的分级将切断伞绳。";
                    end
                case "cutchute"
                    allowed=string(s.phase)=="flight" && s.chute;
                    if allowed, reason="切伞不可撤销；本次飞行无法再次开伞。";
                    else, reason="需要在飞行中先展开降落伞。"; end
            end
        end
    end
end
