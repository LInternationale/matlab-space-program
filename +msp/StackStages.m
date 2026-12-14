classdef StackStages
    methods (Static)
        function c=compile(parts)
            sim=msp.Simulation(); c=sim.Craft;
            catalog=msp.StackStages.catalog();
            ids=catalog.Id;
            edges=[double(parts(1)=="返回舱") find(parts=="分离环") numel(parts)+1];
            stage=struct('End',0,'Dry',0,'Fuel',0,'Thrust',0,'Isp',260);
            stages=repmat(stage,1,0);
            for k=numel(edges)-1:-1:1
                segment=parts(edges(k)+1:edges(k+1)-1);
                if isempty(segment) && k==1, break; end
                if isempty(segment) || any(~ismember(segment,ids))
                    error('msp:Stack','分离环两侧需要部件。');
                end
                counts=arrayfun(@(id)nnz(segment==id),ids);
                thrust=counts.*catalog.Thrust;
                stage.End=edges(k+1)-1;
                stage.Dry=dot(counts,catalog.Dry);
                stage.Fuel=dot(counts,catalog.Fuel);
                stage.Thrust=sum(thrust);
                if stage.Thrust>0, stage.Isp=stage.Thrust/sum(thrust./catalog.Isp); end
                stages(end+1)=stage;
            end
            if any(ismember(parts,["巡游着陆器","深空着陆器"]))
                c=msp.LandingModule.install(c);
            end
            if any(parts=="深空着陆器")
                lander=ids=="深空着陆器";
                c.Lander.Id="deep-space-lander"; c.Lander.Name="深空着陆器";
                c.Lander.DryMass=catalog.Dry(lander); c.Lander.FuelCapacity=catalog.Fuel(lander);
                c.Lander.Thrust=catalog.Thrust(lander); c.Lander.Isp=catalog.Isp(lander);
            end
            if any(ismember(parts,["重型助推级","转移上面级","深空着陆器"]))
                c.ControlTorque=2.5e6; c.WheelTorque=2e4; c.RCSTorque=2e3; c.RCSFuel=75;
            end
            c.AxialParts=parts; c.StackStages=stages;
            [c,~]=msp.StackStages.window(c,1);
        end
        function parts=catalog()
            % SI workshop component ratings. The last three are integrated
            % game stages sized for Earth gravity and lunar transfer.
            parts.Id=["短油箱","长油箱","主发动机","轨道发动机","巡游着陆器", ...
                "重型助推级","转移上面级","深空着陆器"];
            parts.Dry=[40 150 300 140 320 16000 2900 470];
            parts.Fuel=[700 2500 0 0 2400 480000 62000 11000];
            parts.Thrust=[0 0 110000 25000 32000 11.6e6 1.65e6 520000];
            parts.Isp=[1 1 260 320 345 345 425 410];
        end
        function present=hasCapsule(c)
            present=~isfield(c,'AxialParts') || any(string(c.AxialParts)=="返回舱");
        end
        function [c,mode]=window(c,index)
            stages=c.StackStages; n=numel(stages);
            % Existing instruments consume a lower propulsion slot, a final
            % upper slot and a capsule mode. Stowed intermediate stages add
            % their complete wet mass until their own separation boundary.
            c.Fuel1=0; c.Dry1=1; c.Thrust1=0;
            c.Fuel2=0; c.Dry2=1; c.Thrust2=0;
            % Keep the inactive slots deterministic when restoring directly
            % into the retained stage of a multi-stage craft.
            if n>1, c.Isp1=stages(n-1).Isp; end
            if n>0, c.Isp2=stages(n).Isp; end
            if index>n
                if ~msp.StackStages.hasCapsule(c)
                    error('msp:InvalidSnapshot','不能分离作为控制舱的着陆器。');
                end
                mode=3; return;
            end
            top=stages(end); c.Fuel2=top.Fuel; c.Dry2=top.Dry;
            c.Thrust2=top.Thrust; c.Isp2=top.Isp;
            if index==n, mode=2; return; end
            active=stages(index); stowed=stages(index+1:end-1);
            c.Dry1=active.Dry+sum([stowed.Dry])+sum([stowed.Fuel]);
            c.Fuel1=active.Fuel; c.Thrust1=active.Thrust; c.Isp1=active.Isp; mode=1;
        end
        function seq=sequence(snapshot)
            s=snapshot.State; c=snapshot.Craft; stages=c.StackStages;
            capsule=msp.StackStages.hasCapsule(c);
            names=strings(1,0); actions=names; done=false(1,0);
            for k=1:numel(stages)
                if stages(k).Thrust>0
                    names(end+1)="点火第 "+k+" 级"; actions(end+1)="ignite2";
                    if k==1, actions(end)="ignite1"; end
                    done(end+1)=s.stackIndex>k || (s.stackIndex==k && s.stage<3 && s.engineIgnited(s.stage));
                end
                if k==numel(stages) && ~capsule, break; end
                names(end+1)="分离第 "+k+" 级"; actions(end+1)="separate1"; done(end+1)=s.stackIndex>k;
            end
            if capsule
                names=[names,"展开主伞","切断伞绳"]; actions=[actions,"chute","cutchute"];
                done=[done,s.chute || s.chuteCut,s.chuteCut];
            else
                names(end+1)="抛整流罩"; actions(end+1)="fairing"; done(end+1)=s.fairingJettisoned;
            end
            seq=msp.StagingSequence.hardwareRows(snapshot,names,actions,done);
        end
    end
end
