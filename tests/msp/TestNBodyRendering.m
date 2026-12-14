classdef TestNBodyRendering < matlab.unittest.TestCase
    %TESTNBODYRENDERING Numerical future paths, cache lifetime and map scale.
    methods (TestClassSetup)
        function projectPath(testCase)
            root=fileparts(fileparts(fileparts(mfilename('fullpath'))));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(root));
        end
    end
    methods (Test)
        function spacecraftMapShowsPerturbedFutureRatherThanClosedConic(testCase)
            [renderer,fig,~,model]=testCase.scene(); snapshot=model.snapshot();
            initial=model.exportState();
            renderer.update(snapshot,'orbit','chase');
            path=findall(fig,'Tag','msp-current-orbit'); info=path.UserData;
            testCase.verifyEqual(info.Model,"nbody");
            testCase.verifyGreaterThan(numel(info.Times),20);
            points=snapshot.World.Radius*[path.XData;path.YData;path.ZData];
            testCase.verifyEqual(points(:,1),snapshot.State.r,'AbsTol',1e-8);
            elapsed=info.Times(end)-snapshot.State.t;
            unperturbed=msp.ManeuverPlanner.propagate(snapshot.State.r,snapshot.State.v, ...
                snapshot.World.Mu,elapsed);
            testCase.verifyGreaterThan(norm(points(:,end)-unperturbed),1);
            testCase.verifyEqual(model.exportState(),initial);
            testCase.verifyEqual(string(path.LineStyle),"-");
        end

        function cameraAndPauseReuseCoastButFlightAndImpulseInvalidate(testCase)
            [renderer,fig,~,model]=testCase.scene(); snapshot=model.snapshot();
            renderer.update(snapshot,'flight','chase');
            path=findall(fig,'Tag','msp-current-orbit');
            testCase.verifyEmpty(path.UserData);
            renderer.update(snapshot,'orbit','chase');
            revision=path.UserData.Revision;
            renderer.orbitCamera(12,-8); renderer.zoom(.9);
            renderer.setMapFocus('craft'); renderer.update(snapshot,'orbit','chase');
            testCase.verifyEqual(path.UserData.Revision,revision);
            model.step(2.1,struct('throttle',0,'sas','manual'));
            snapshot=model.snapshot(); renderer.update(snapshot,'orbit','chase');
            testCase.verifyEqual(path.UserData.Revision,revision+1);
            testCase.verifyEqual(path.UserData.SourceEpoch,snapshot.State.t,'AbsTol',1e-12);
            snapshot.State.v=snapshot.State.v+[0;2;0];
            renderer.update(snapshot,'orbit','chase');
            testCase.verifyEqual(path.UserData.Revision,revision+2);
            renderer.reset(); renderer.update(snapshot,'orbit','chase');
            testCase.verifyEqual(path.UserData.Revision,revision+3);
        end

        function celestialTracksUseFutureHomeFrameAndRefreshIndependently(testCase)
            [renderer,fig,ax,model]=testCase.scene(); snapshot=model.snapshot();
            renderer.update(snapshot,'orbit','chase');
            guide=findall(fig,'Tag','msp-body-orbit-lith'); info=guide.UserData;
            testCase.verifyEqual(info.Model,"nbody");
            points=snapshot.World.Radius*[guide.XData;guide.YData;guide.ZData];
            testCase.verifyGreaterThan(info.Times(end)-snapshot.State.t,7200);
            testCase.verifyTrue(isfield(info,'IsPeriodic'));
            for index=[1 37 numel(info.Times)]
                states=msp.CelestialEphemeris.stateAt(snapshot.World.System,info.Times(index));
                ids=string({states.Id});
                expected=states(ids=="lith").Position-states(ids==snapshot.World.BodyId).Position;
                testCase.verifyEqual(points(:,index),expected,'AbsTol',1e-6);
            end
            renderer.setMapFocus('body:lith'); renderer.orbitCamera(8,4);
            testCase.verifyEqual(guide.UserData.Revision,info.Revision);
            snapshot.State.t=10;
            snapshot.Celestial=msp.CelestialEphemeris.stateAt(snapshot.World.System,10);
            renderer.update(snapshot,'orbit','chase');
            testCase.verifyEqual(guide.UserData.Revision,info.Revision);
            ids=string({snapshot.Celestial.Id});
            center=(snapshot.Celestial(ids=="lith").Position- ...
                snapshot.Celestial(ids==snapshot.World.BodyId).Position)/snapshot.World.Radius;
            testCase.verifyEqual(ax.CameraTarget,center','AbsTol',1e-12);
            snapshot.State.t=31;
            snapshot.Celestial=msp.CelestialEphemeris.stateAt(snapshot.World.System,31);
            renderer.update(snapshot,'orbit','chase');
            testCase.verifyEqual(guide.UserData.Revision,info.Revision+1);
            testCase.verifyEqual(guide.UserData.SourceEpoch,31);
        end

        function systemViewIncludesDistantManeuverWithoutChangingLocalFocus(testCase)
            [renderer,fig,ax,model]=testCase.scene(); snapshot=model.snapshot();
            radius=snapshot.World.Radius; position=snapshot.State.r;
            plan=struct('Position',position,'CoastPath',position, ...
                'PlannedPath',[position radius*[80;20;15]], ...
                'DeltaVelocity',[10;20;30],'Components',[10;20;30],'Basis',eye(3));
            renderer.setManeuver(plan); renderer.update(snapshot,'orbit','chase');
            testCase.verifyLessThanOrEqual(ax.XLim(2),12);
            path=findall(fig,'Tag','msp-maneuver-path');
            testCase.verifyEqual([path.XData;path.YData;path.ZData],plan.PlannedPath/radius,'AbsTol',1e-12);
            renderer.setMapFocus('system');
            testCase.verifyGreaterThan(ax.XLim(2),80);
            renderer.setMapFocus('craft');
            testCase.verifyEqual(ax.CameraTarget,position'/radius,'AbsTol',1e-12);
            testCase.verifyLessThan(norm(ax.CameraPosition-ax.CameraTarget),2);
        end
    end
    methods (Access=private)
        function [renderer,fig,ax,model]=scene(testCase)
            system=loadTestSystem();
            system.Dynamics.Ephemeris="nbody";
            system.Dynamics.SpacecraftGravity="nbody";
            model=msp.Simulation(msp.WorldDefinition.flightWorld(system));
            model.loadScenario('orbit');
            fig=uifigure('Visible','off','Position',[100 100 1280 850]);
            testCase.addTeardown(@()delete(fig));
            grid=uigridlayout(fig,[1 1]); ax=uiaxes(grid); renderer=msp.SceneRenderer(ax);
            testCase.addTeardown(@()delete(renderer));
        end
    end
end
