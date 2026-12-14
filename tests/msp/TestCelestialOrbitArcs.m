classdef TestCelestialOrbitArcs < matlab.unittest.TestCase
    %TESTCELESTIALORBITARCS Time-directed real ephemerides and fading history.
    methods (TestClassSetup)
        function projectPath(testCase)
            root=fileparts(fileparts(fileparts(mfilename('fullpath'))));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(root));
        end
    end

    methods (Test)
        function periodicFutureStopsAfterOneRecurrenceAndHistoryFades(testCase)
            [renderer,fig,snapshot]=testCase.scene();
            renderer.sync(snapshot); renderer.updateMap();
            future=findall(fig,'Tag','msp-body-orbit-lith'); data=future.UserData;
            past=findall(fig,'Tag','msp-body-history-lith');
            testCase.verifyEqual(data.Model,"kepler");
            testCase.verifyTrue(data.IsPeriodic);
            testCase.verifyEqual(data.Times(1),snapshot.State.t);
            testCase.verifyGreaterThan(min(diff(data.Times)),0);
            states=snapshot.Celestial;
            relativeR=states(2).Position-states(1).Position;
            relativeV=states(2).Velocity-states(1).Velocity;
            bodies=snapshot.World.System.Bodies;
            elements=msp.ManeuverPlanner.elements(relativeR,relativeV,bodies(1).Mu+bodies(2).Mu,bodies(1).Radius);
            elapsed=data.Times(end)-snapshot.State.t;
            testCase.verifyGreaterThan(elapsed,.9*elements.Period);
            testCase.verifyLessThan(elapsed,1.05*elements.Period);
            testCase.verifyEqual(string(past.Visible),"on");
            testCase.verifyLessThan(past.UserData.Duration,.2*elapsed);
            testCase.verifyEqual(max(past.UserData.Times),snapshot.State.t);
            testCase.verifyLessThanOrEqual(min(past.FaceVertexAlphaData),1e-12);
            testCase.verifyEqual(max(past.FaceVertexAlphaData),.65,'AbsTol',1e-12);
            testCase.verifyGreaterThanOrEqual(min(diff(past.FaceVertexAlphaData)),0);
            testCase.verifyEqual(string(future.HitTest),"off");
            testCase.verifyEqual(string(future.PickableParts),"none");
            testCase.verifyEqual(string(past.HitTest),"off");
            testCase.verifyEqual(string(past.PickableParts),"none");
            marker=findall(fig,'Tag','msp-body-marker-lith');
            testCase.verifyEqual(marker.UserData.Kind,"celestial-body");
            testCase.verifyEqual(string(marker.HitTest),"on");
        end

        function hierarchicalPathsFollowTheirMovingParent(testCase)
            system=TestCelestialOrbitArcs.keplerSystem();
            radius=180000; moon=system.Bodies(2);
            system.Bodies(3).ParentId="lith";
            system.Bodies(3).InitialPosition=moon.InitialPosition+[radius;0;0];
            system.Bodies(3).InitialVelocity=moon.InitialVelocity+ ...
                [0;sqrt((moon.Mu+system.Bodies(3).Mu)/radius);0];
            [renderer,fig,snapshot]=testCase.scene(system);
            renderer.sync(snapshot); renderer.updateMap();
            guide=findall(fig,'Tag','msp-body-orbit-vela'); data=guide.UserData;
            testCase.verifyTrue(data.IsPeriodic);
            testCase.verifyEqual(data.ReferenceBodyId,"lith");
            points=snapshot.World.Radius*[guide.XData;guide.YData;guide.ZData];
            for index=unique([1 round(numel(data.Times)/2) numel(data.Times)])
                states=msp.CelestialEphemeris.stateAt(system,data.Times(index));
                testCase.verifyEqual(points(:,index),states(3).Position-states(1).Position,'AbsTol',1e-6);
            end
            host=findall(fig,'Tag','msp-body-orbit-lith');
            testCase.verifyEqual(data.Times([1 end]),host.UserData.Times([1 end]));
            history=findall(fig,'Tag','msp-body-history-vela');
            testCase.verifyEqual(diff(history.UserData.Times([1 end])), ...
                .1*diff(data.Times([1 end])),'RelTol',1e-12);
        end

        function cacheRefreshesByTimeWhileEveryFrameAnchorsTheCurrentBody(testCase)
            [renderer,fig,snapshot]=testCase.scene();
            renderer.sync(snapshot); renderer.updateMap();
            guide=findall(fig,'Tag','msp-body-orbit-lith'); revision=guide.UserData.Revision;
            for time=[10 31 0]
                snapshot.State.t=time;
                snapshot.Celestial=msp.CelestialEphemeris.stateAt(snapshot.World.System,time);
                renderer.sync(snapshot); renderer.updateMap();
                expected=snapshot.Celestial(2).Position-snapshot.Celestial(1).Position;
                testCase.verifyEqual(snapshot.World.Radius*[guide.XData(1);guide.YData(1);guide.ZData(1)], ...
                    expected,'AbsTol',1e-6);
                if time~=10, revision=revision+1; end
                testCase.verifyEqual(guide.UserData.Revision,revision);
                past=findall(fig,'Tag','msp-body-history-lith');
                testCase.verifyLessThanOrEqual(max(past.UserData.Times),time);
            end
            snapshot.Celestial(2).Position=snapshot.Celestial(2).Position+[123;456;789];
            renderer.sync(snapshot); renderer.updateMap();
            expected=snapshot.Celestial(2).Position-snapshot.Celestial(1).Position;
            testCase.verifyEqual(snapshot.World.Radius*[guide.XData(1);guide.YData(1);guide.ZData(1)], ...
                expected,'AbsTol',1e-6);
            testCase.verifyEqual(guide.UserData.Revision,revision);
        end

        function rotatingCameraRestoresCurrentGuideAndDistantMarker(testCase)
            system=TestCelestialOrbitArcs.keplerSystem();
            system.Metadata.ApparentSizeRendering=true;
            [renderer,fig,snapshot]=testCase.scene(system);
            renderer.sync(snapshot); renderer.updateMap();
            mesh=findall(fig,'Tag','msp-map-body-lith');
            marker=findall(fig,'Tag','msp-body-marker-lith');
            guide=findall(fig,'Tag','msp-body-orbit-lith');
            camera=[0 0 1e7]; viewport=[800 600];
            renderer.setMapView(camera,[0 0 1],[1 0 0],[0 1 0],38,viewport);
            testCase.verifyEqual(string(marker.Parent.Visible),"off");
            snapshot.State.t=10;
            snapshot.Celestial=msp.CelestialEphemeris.stateAt(system,10);
            renderer.sync(snapshot); renderer.updateMap();
            renderer.setMapView(camera,[0 0 -1],[1 0 0],[0 1 0],38,viewport);
            testCase.verifyEqual(string(marker.Parent.Visible),"on");
            testCase.verifyEqual(string(marker.Visible),"on");
            testCase.verifyEqual(string(mesh.Visible),"off");
            testCase.verifyEqual(guide.UserData.Times(1),10);
            [center,radius]=renderer.bodyFocus("lith");
            renderer.setMapView(center+[0 0 4*radius],[0 0 -1],[1 0 0],[0 1 0],38,viewport);
            testCase.verifyEqual(string(mesh.Visible),"on");
            points=[mesh.XData(:)';mesh.YData(:)';mesh.ZData(:)'];
            testCase.verifyEqual(vecnorm(points-center',2,1),radius*ones(1,size(points,2)),'AbsTol',1e-12);
        end

        function worldReplacementDeletesHistoryAndUnknownProvidersKeepTheirMeshes(testCase)
            [renderer,fig,snapshot]=testCase.scene();
            renderer.sync(snapshot); renderer.updateMap();
            old=findall(fig,'Tag','msp-body-history-lith');
            snapshot.World.System.Dynamics.Ephemeris="supplied-snapshot";
            renderer.sync(snapshot); renderer.updateMap();
            testCase.verifyFalse(isgraphics(old));
            guide=findall(fig,'Tag','msp-body-orbit-lith');
            history=findall(fig,'Tag','msp-body-history-lith');
            testCase.verifyEqual(string(guide.Visible),"off");
            testCase.verifyEqual(string(history.Visible),"off");
            testCase.verifyEmpty(guide.UserData);
            mesh=findall(fig,'Tag','msp-map-body-lith');
            testCase.verifyEqual(string(mesh.Visible),"on");
            [center,~,found]=renderer.bodyFocus("lith");
            testCase.verifyTrue(found);
            testCase.verifyEqual(center,(snapshot.Celestial(2).Position-snapshot.Celestial(1).Position)'/ ...
                snapshot.World.Radius,'AbsTol',1e-12);
        end
    end

    methods (Access=private)
        function [renderer,fig,snapshot]=scene(testCase,system)
            if nargin<2, system=TestCelestialOrbitArcs.keplerSystem(); end
            model=msp.Simulation(msp.WorldDefinition.flightWorld(system));
            model.loadScenario('orbit'); snapshot=model.snapshot();
            fig=uifigure('Visible','off'); testCase.addTeardown(@()delete(fig));
            ax=uiaxes(fig); group=hgtransform('Parent',ax);
            renderer=msp.CelestialRenderer(group,ax);
            testCase.addTeardown(@()delete(renderer));
        end
    end

    methods (Static,Access=private)
        function system=keplerSystem()
            system=loadTestSystem();
            system.Dynamics.Ephemeris="kepler";
            system.Dynamics.SpacecraftGravity="home-central";
        end
    end
end
