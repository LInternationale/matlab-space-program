classdef TestManeuverRoute < matlab.unittest.TestCase
    methods (TestClassSetup)
        function projectPath(testCase)
            root=fileparts(fileparts(fileparts(mfilename('fullpath'))));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(root));
        end
    end
    methods (Test)
        function chronologicalImpulsesUseThePreviousPhysicalEndpoint(testCase)
            snapshot=testCase.orbit(); before=snapshot;
            nodes={struct('Epoch',100,'DeltaVelocity',[0;20;5],'QueueIndex',2), ...
                struct('Epoch',400,'DeltaVelocity',[-10;-15;2],'QueueIndex',3)};
            route=msp.ManeuverRoute.build(snapshot,nodes,[],struct('Horizon',1000,'MaxSamples',257));
            testCase.verifyFalse(route.Blocked);
            testCase.verifyEqual(numel(route.Segments),2);
            testCase.verifyEqual([route.Segments.NodeIndex],[2 3]);
            testCase.verifyEqual(route.Nodes(2).Position,route.Segments(1).Trace.EndPosition);
            testCase.verifyEqual(route.Nodes(2).PreVelocity,route.Segments(1).Trace.EndVelocity);
            for k=1:2
                testCase.verifyEqual(route.Nodes(k).PostVelocity-route.Nodes(k).PreVelocity, ...
                    nodes{k}.DeltaVelocity,'AbsTol',1e-10);
                testCase.verifyEqual(route.Segments(k).Trace.Positions(:,1),route.Nodes(k).Position);
                testCase.verifyEqual(route.Segments(k).Trace.Velocities(:,1),route.Nodes(k).PostVelocity);
                index=find(route.CombinedTrace.Times==nodes{k}.Epoch,1);
                testCase.verifyEqual(route.CombinedTrace.Velocities(:,index),route.Nodes(k).PostVelocity);
            end
            [r,v]=msp.ManeuverPlanner.propagate(snapshot.State.r,snapshot.State.v,snapshot.World.Mu,100);
            [second,~]=msp.ManeuverPlanner.propagate(r,v+nodes{1}.DeltaVelocity,snapshot.World.Mu,300);
            testCase.verifyEqual(route.Nodes(2).Position,second,'AbsTol',.5);
            testCase.verifyEqual(route.ActualTrace.PickMaxEpoch,100);
            testCase.verifyEqual(route.PreNodeTrace.EndTime,100);
            testCase.verifyEqual(route.CoastPath,route.PreNodeTrace.Positions);
            testCase.verifyEqual(snapshot,before);
        end

        function draftComponentsResolveAtEachFreshlyPropagatedNode(testCase)
            snapshot=testCase.orbit();
            nodes={struct('Epoch',100,'DeltaVelocity',[100;0;0],'Components',[20;5;3], ...
                'UseLocalComponents',true,'QueueIndex',2), ...
                struct('Epoch',300,'DeltaVelocity',[0;100;0],'Components',[-10;7;-2], ...
                'UseLocalComponents',true,'QueueIndex',3)};
            route=msp.ManeuverRoute.build(snapshot,nodes,[],struct('Horizon',700,'MaxSamples',257));
            testCase.verifyFalse(route.Blocked);
            testCase.verifyEqual([route.Nodes.NodeIndex],[2 3]);
            for k=1:2
                node=route.Nodes(k);
                reference=msp.ReferenceFrame.describe(snapshot.World,node.Epoch,node.Position,node.PreVelocity,"");
                [basis,valid]=msp.NavigationFrame.basis(reference.Position,reference.Velocity);
                testCase.verifyTrue(all(valid)); expected=basis*nodes{k}.Components;
                testCase.verifyEqual(node.DeltaVelocity,expected,'AbsTol',1e-11);
                testCase.verifyEqual(node.PostVelocity-node.PreVelocity,expected,'AbsTol',1e-10);
                testCase.verifyGreaterThan(norm(node.DeltaVelocity-nodes{k}.DeltaVelocity),50);
            end
        end

        function lateActiveRemainingImpulseUsesItsEffectiveEpoch(testCase)
            snapshot=testCase.orbit(); snapshot.State.t=100;
            node=struct('Epoch',90,'OriginalEpoch',90,'EffectiveEpoch',100, ...
                'DeltaVelocity',[3;7;0],'QueueIndex',1);
            route=msp.ManeuverRoute.build(snapshot,node,[],struct('Horizon',300,'MaxSamples',129));
            testCase.verifyEqual(route.Nodes.Epoch,100);
            testCase.verifyEqual(route.Nodes.OriginalEpoch,90);
            testCase.verifyEqual(route.Nodes.Position,snapshot.State.r);
            testCase.verifyEqual(route.Nodes.PostVelocity,snapshot.State.v+node.DeltaVelocity);
            stale=rmfield(node,'EffectiveEpoch');
            testCase.verifyError(@()msp.ManeuverRoute.build(snapshot,stale),'msp:InvalidRoute');
        end

        function periodCutDoesNotMoveOrSkipTheNextPhysicalNode(testCase)
            snapshot=testCase.orbit(); world=snapshot.World;
            radius=norm(snapshot.State.r); period=2*pi*sqrt(radius^3/world.Mu);
            next=20+2.3*period;
            nodes={struct('Epoch',20,'DeltaVelocity',zeros(3,1)), ...
                struct('Epoch',next,'DeltaVelocity',[0;5;0])};
            route=msp.ManeuverRoute.build(snapshot,nodes,[],struct('Horizon',300,'MaxSamples',257));
            first=route.Segments(1).Trace;
            testCase.verifyTrue(first.IsPeriodic);
            testCase.verifyLessThan(first.DisplayEndTime,next);
            testCase.verifyEqual(first.EndTime,next);
            testCase.verifyEqual(first.PickMaxEpoch,first.DisplayEndTime);
            testCase.verifyEqual(route.Nodes(2).Position,first.EndPosition);
            testCase.verifyEqual(route.Segments(2).StartEpoch,next);
            testCase.verifyFalse(isfield(route.CombinedTrace,'DisplayEndTime'));
            testCase.verifyTrue(any(route.CombinedTrace.Times==next));
            testCase.verifyEqual(route.CombinedTrace.EndTime,next+300);
            beyond=first.DisplayEndTime+50;
            sampled=msp.OrbitCurve.sampleTrace(first,beyond);
            [position,velocity]=msp.ManeuverPlanner.propagate(route.Nodes(1).Position, ...
                route.Nodes(1).PostVelocity,world.Mu,beyond-route.Nodes(1).Epoch);
            testCase.verifyEqual(sampled,[position;velocity],'AbsTol',2);
            testCase.verifyEqual(msp.OrbitCurve.sampleTrace(route.CombinedTrace,beyond),sampled,'AbsTol',1e-8);
        end

        function atmosphereBeforeTheFirstNodeBlocksTheHypotheticalChain(testCase)
            snapshot=testCase.orbit();
            snapshot.State.r=[snapshot.World.Radius+snapshot.World.AtmosphereHeight+1;0;0];
            snapshot.State.v=[-400;10;0];
            node=struct('Epoch',10,'DeltaVelocity',[0;100;0]);
            route=msp.ManeuverRoute.build(snapshot,node,[],struct('Horizon',100));
            testCase.verifyTrue(route.Blocked);
            testCase.verifyEmpty(route.Segments);
            testCase.verifyEmpty(route.Nodes);
            testCase.verifyEqual(route.CombinedTrace.Event.Kind,"atmosphere");
            testCase.verifyLessThan(route.CombinedTrace.EndTime,node.Epoch);
        end

        function validActualDenseTraceIsReusedAndEmptyQueueStillHasACoast(testCase)
            snapshot=testCase.orbit();
            raw=msp.TrajectoryPredictor.propagate(snapshot.World,0,snapshot.State.r,snapshot.State.v,600, ...
                struct('DenseOutput',true,'Samples',2));
            raw.ReuseWitness=17;
            route=msp.ManeuverRoute.build(snapshot,{},raw,struct('MaxSamples',129));
            testCase.verifyEmpty(route.Segments);
            testCase.verifyEqual(route.ActualTrace.ReuseWitness,17);
            testCase.verifyEqual(route.ActualTrace.Segments,raw.Segments);
            testCase.verifyEqual(route.CombinedTrace.EndPosition,raw.EndPosition);
            testCase.verifyEqual(route.ActualTrace.PickMaxEpoch,route.ActualTrace.DisplayEndTime);
            changed=snapshot; changed.State.v(1)=1;
            rebuilt=msp.ManeuverRoute.build(changed,{},raw,struct('Horizon',100,'MaxSamples',129));
            testCase.verifyFalse(isfield(rebuilt.ActualTrace,'ReuseWitness'));
            testCase.verifyEqual(rebuilt.ActualTrace.Velocities(:,1),changed.State.v);
        end

        function nodeOrderingAndInputStateArePreserved(testCase)
            snapshot=testCase.orbit(); before=snapshot;
            node=struct('Epoch',100,'DeltaVelocity',[0;1;0]);
            testCase.verifyError(@()msp.ManeuverRoute.build(snapshot,{node,node}),'msp:InvalidRoute');
            node.DeltaVelocity(1)=NaN;
            testCase.verifyError(@()msp.ManeuverRoute.build(snapshot,node),'msp:InvalidRoute');
            testCase.verifyEqual(snapshot,before);
        end
    end
    methods (Static,Access=private)
        function snapshot=orbit()
            model=msp.Simulation(); model.loadScenario('orbit'); snapshot=model.snapshot();
            radius=snapshot.World.Radius+65000;
            snapshot.State.r=[radius;0;0];
            snapshot.State.v=[0;sqrt(snapshot.World.Mu/radius);0];
        end
    end
end
