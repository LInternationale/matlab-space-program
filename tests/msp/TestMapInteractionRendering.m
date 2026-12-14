classdef TestMapInteractionRendering < matlab.unittest.TestCase
    methods (TestClassSetup)
        function projectPath(testCase)
            root=fileparts(fileparts(fileparts(mfilename('fullpath'))));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(root));
        end
    end
    methods (Test)
        function collapsedNodeRemainsPickableWhileHandlesAreHidden(testCase)
            [renderer,fig,~,snapshot]=testCase.scene(false);
            plan=msp.ManeuverPlanner.create(snapshot,90,[20;0;0]);
            renderer.setManeuver(plan); renderer.update(snapshot,'orbit','chase');
            node=findall(fig,'Tag','msp-maneuver-node');
            handle=findall(fig,'Tag','msp-maneuver-handle-1');
            path=findall(fig,'Tag','msp-maneuver-path');
            testCase.verifyTrue(renderer.isManeuverNode(node));
            testCase.verifyFalse(renderer.isManeuverNode(handle));
            renderer.setManeuverExpanded(false);
            testCase.verifyEqual(string(handle.Visible),"off");
            testCase.verifyEqual(string(path.Visible),"on");
            testCase.verifyEqual(string(node.HitTest),"on");
            testCase.verifyFalse(renderer.beginManeuverDrag(handle,[200 200]));
            renderer.setManeuver(plan); renderer.update(snapshot,'orbit','chase');
            testCase.verifyEqual(string(handle.Visible),"off");
            renderer.setManeuverExpanded(true);
            testCase.verifyEqual(string(handle.Visible),"on");
            renderer.update(snapshot,'flight','chase');
            testCase.verifyFalse(renderer.isManeuverNode(node));
        end

        function zeroCostPreviewDoesNotOverdrawCurrentOrbit(testCase)
            [renderer,fig,~,snapshot]=testCase.scene(false);
            plan=msp.ManeuverPlanner.create(snapshot,90,[0;0;0]);
            renderer.setManeuver(plan); renderer.update(snapshot,'orbit','chase');
            path=findall(fig,'Tag','msp-maneuver-path');
            coast=findall(fig,'Tag','msp-maneuver-coast');
            node=findall(fig,'Tag','msp-maneuver-node');
            testCase.verifyEqual(string(path.Visible),"off");
            testCase.verifyEqual(string(coast.Visible),"off");
            testCase.verifyEqual(string(node.Visible),"on");
            testCase.verifyTrue(renderer.isManeuverNode(node));
            plan=msp.ManeuverPlanner.create(snapshot,90,[20;0;0]);
            renderer.setManeuver(plan); renderer.update(snapshot,'orbit','chase');
            testCase.verifyEqual(string(path.Visible),"on");
            testCase.verifyEqual(string(coast.Visible),"on");
        end

        function centralDiamondWinsWhenNativeHitFindsAnOverlappingHandle(testCase)
            [renderer,fig,ax,snapshot]=testCase.scene(false);
            plan=msp.ManeuverPlanner.create(snapshot,90,[20;0;0]);
            renderer.setManeuver(plan); renderer.update(snapshot,'orbit','chase');
            pixel=testCase.project(ax,plan.Position/snapshot.World.Radius);
            handle=findall(fig,'Tag','msp-maneuver-handle-1');
            globe=findall(fig,'Tag','msp-map-planet');
            testCase.verifyTrue(renderer.isManeuverNode(handle,pixel));
            testCase.verifyTrue(renderer.isManeuverNode(handle,pixel+[8;0]));
            testCase.verifyFalse(renderer.isManeuverNode(handle,pixel+[11;0]));
            testCase.verifyFalse(renderer.isManeuverNode(globe,pixel));
            testCase.verifyFalse(renderer.isManeuverNode(handle));
        end

        function bothGravityModesExposeFutureTimeDirectedPicking(testCase)
            for numerical=[false true]
                [renderer,fig,ax,snapshot]=testCase.scene(numerical);
                path=findall(fig,'Tag','msp-current-orbit');
                points=[path.XData;path.YData;path.ZData]; times=path.UserData.Times;
                testCase.verifyTrue(all(diff(times)>0));
                testCase.verifyEqual(points(:,1),snapshot.State.r/snapshot.World.Radius,'AbsTol',1e-12);
                index=25;
                mouse=testCase.project(ax,points(:,index));
                [epoch,position,hit]=renderer.pickOrbit(mouse);
                testCase.verifyTrue(hit);
                testCase.verifyEqual(epoch,times(index),'AbsTol',1e-8);
                testCase.verifyEqual(position,snapshot.World.Radius*points(:,index),'AbsTol',1e-5);
                if ~numerical
                    expected=msp.ManeuverPlanner.propagate(snapshot.State.r,snapshot.State.v, ...
                        snapshot.World.Mu,times(index)-snapshot.State.t);
                    testCase.verifyLessThan(norm(position-expected),2);
                end
            end
        end

        function nodeEpochDragFreezesSourceAndCameraUntilRelease(testCase)
            [renderer,fig,ax,snapshot]=testCase.scene(true);
            plan=msp.ManeuverPlanner.create(snapshot,90,[20;0;0]);
            renderer.setManeuver(plan); renderer.setMapFocus('maneuver');
            path=findall(fig,'Tag','msp-current-orbit');
            points=[path.XData;path.YData;path.ZData]; times=path.UserData.Times;
            mouse=testCase.project(ax,points(:,25));
            [expectedEpoch,expectedPoint]=renderer.pickOrbit(mouse);
            position=ax.CameraPosition; target=ax.CameraTarget;
            testCase.verifyTrue(renderer.beginOrbitNodeDrag());
            plan.Position=plan.Position+[.5;0;0]*snapshot.World.Radius;
            renderer.setManeuver(plan);
            snapshot.State.t=snapshot.State.t+3;
            snapshot.State.v=snapshot.State.v+[0;4;0];
            renderer.update(snapshot,'orbit','chase');
            testCase.verifyEqual(ax.CameraPosition,position,'AbsTol',1e-12);
            testCase.verifyEqual(ax.CameraTarget,target,'AbsTol',1e-12);
            testCase.verifyEqual(path.UserData.Times,times);
            [epoch,point,hit]=renderer.pickOrbit(mouse,Inf);
            testCase.verifyTrue(hit); testCase.verifyEqual(epoch,expectedEpoch,'AbsTol',1e-8);
            testCase.verifyEqual(point,expectedPoint,'AbsTol',1e-5);
            renderer.endOrbitNodeDrag(); renderer.update(snapshot,'orbit','chase');
            testCase.verifyEqual(ax.CameraTarget,plan.Position'/snapshot.World.Radius,'AbsTol',1e-12);
            testCase.verifyEqual(path.UserData.SourceEpoch,snapshot.State.t);
        end

        function celestialSurfacesMarkersAndLabelsShareStableBodyIds(testCase)
            [renderer,fig,~,snapshot]=testCase.scene(true);
            for tag=["msp-map-body-lith","msp-body-marker-lith","msp-body-label-lith"]
                handle=findall(fig,'Tag',char(tag));
                testCase.assertNumElements(handle,1);
                testCase.verifyEqual(renderer.bodyIdForObject(handle),"lith");
                testCase.verifyEqual(string(handle.HitTest),"on");
            end
            for tag=["msp-map-planet","msp-home-label"]
                handle=findall(fig,'Tag',char(tag));
                testCase.verifyEqual(renderer.bodyIdForObject(handle),string(snapshot.World.BodyId));
            end
            soi=findall(fig,'Tag','msp-body-soi-lith');
            region=msp.ReferenceFrame.regions(snapshot.World,snapshot.State.t);
            region=region(string({region.Id})=="lith");
            points=snapshot.World.Radius*[soi.XData;soi.YData;soi.ZData];
            points=points(:,all(isfinite(points),1));
            testCase.verifyEqual(vecnorm(points-region.Center), ...
                repmat(region.Radius,1,size(points,2)),'AbsTol',1e-6);
            testCase.verifyEqual(string(soi.HitTest),"off");
        end

        function moonSurfaceUsesMoonRadiusAndKeepsHomeInSky(testCase)
            [renderer,fig,ax,snapshot]=testCase.scene(true);
            region=msp.ReferenceFrame.regions(snapshot.World,snapshot.State.t);
            region=region(string({region.Id})=="lith");
            body=snapshot.World.System.Bodies(string({snapshot.World.System.Bodies.Id})=="lith");
            altitude=400;
            snapshot.State.r=region.Center+[body.Radius+altitude;0;0];
            snapshot.State.v=region.Velocity;
            snapshot.Reference=msp.ReferenceFrame.describe(snapshot.World,snapshot.State.t, ...
                snapshot.State.r,snapshot.State.v,"lith");
            snapshot.Telemetry.altitude=altitude;
            renderer.update(snapshot,'orbit','chase');
            map=findall(fig,'Tag','msp-map-body-lith');
            points=[map.XData;map.YData;map.ZData];
            camera=ax.CameraTarget;
            snapshot.Reference=msp.ReferenceFrame.describe(snapshot.World,snapshot.State.t, ...
                snapshot.State.r,snapshot.State.v,snapshot.World.BodyId);
            renderer.update(snapshot,'orbit','chase');
            testCase.verifyEqual([map.XData;map.YData;map.ZData],points,'AbsTol',1e-12);
            testCase.verifyEqual(ax.CameraTarget,camera,'AbsTol',1e-12);
            snapshot.Reference=msp.ReferenceFrame.describe(snapshot.World,snapshot.State.t, ...
                snapshot.State.r,snapshot.State.v,"lith");
            renderer.update(snapshot,'flight','chase');
            ground=findall(fig,'Tag','msp-local-surface');
            mid=(size(ground.ZData,1)+1)/2;
            camera=ground.Parent.CameraPosition(:);
            rendered=[ground.XData(mid,mid);ground.YData(mid,mid);ground.ZData(mid,mid)]-camera;
            footpoint=[0;0;-altitude]/snapshot.World.Radius-camera;
            testCase.verifyEqual(rendered/norm(rendered),footpoint/norm(footpoint),'AbsTol',1e-8);
            testCase.verifyEqual(string(ground.Visible),"on");
            moon=findall(fig,'Tag','msp-flight-body-lith');
            home=findall(fig,'Tag','msp-flight-planet');
            testCase.verifyEqual(string(moon.Visible),"off");
            testCase.verifyEqual(string(home.Visible),"on");
            renderer.orbitCamera(0,-180);
            testCase.verifyLessThan(ax.CameraPosition(3),ax.CameraTarget(3));
        end
    end
    methods (Access=private)
        function [renderer,fig,ax,snapshot]=scene(testCase,numerical)
            if numerical
                model=msp.Simulation(msp.WorldDefinition.flightWorld(loadTestSystem()));
            else
                model=msp.Simulation();
            end
            model.loadScenario('orbit'); snapshot=model.snapshot();
            fig=uifigure('Visible','off','Position',[100 100 1280 850]);
            testCase.addTeardown(@()delete(fig));
            grid=uigridlayout(fig,[1 1]); ax=uiaxes(grid); renderer=msp.SceneRenderer(ax);
            testCase.addTeardown(@()delete(renderer));
            renderer.update(snapshot,'orbit','chase');
        end
    end
    methods (Static,Access=private)
        function xy=project(ax,point)
            camera=struct('Position',ax.CameraPosition,'Target',ax.CameraTarget, ...
                'UpVector',ax.CameraUpVector,'ViewAngle',ax.CameraViewAngle);
            xy=msp.OrbitPicking.project(point,camera,getpixelposition(ax,true));
        end
    end
end
