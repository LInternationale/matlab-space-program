classdef TestNavigationInstruments < matlab.unittest.TestCase
    %TESTNAVIGATIONINSTRUMENTS Shared velocity frames and attitude-ball signs.
    methods (TestClassSetup)
        function addProjectPath(testCase)
            root=fileparts(fileparts(fileparts(mfilename('fullpath'))));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(root));
        end
    end

    methods (Test)
        function eccentricVelocityFrameIsOrthonormalAndOutward(testCase)
            [frame,valid]=msp.NavigationFrame.basis([5;0;0],[3;4;0]);
            expected=[.6 .8 0;.8 -.6 0;0 0 1];
            testCase.verifyEqual(frame,expected,'AbsTol',1e-12);
            testCase.verifyEqual(frame'*frame,eye(3),'AbsTol',1e-12);
            testCase.verifyEqual(valid,true(1,3));
            testCase.verifyGreaterThan(dot(frame(:,2),[5;0;0]),0);
        end

        function frameRotatesWithTheOrbit(testCase)
            r=[4;-1;3]; v=[-2;5;1];
            rotation=[0 -1 0;0 0 1;-1 0 0];
            frame=msp.NavigationFrame.basis(r,v);
            rotated=msp.NavigationFrame.basis(rotation*r,rotation*v);
            testCase.verifyEqual(rotated,rotation*frame,'AbsTol',1e-12);
            testCase.verifyEqual(msp.NavigationFrame.basis(r*1e7,v*.01), ...
                frame,'AbsTol',1e-12);
        end

        function radialFlightHasNoInventedNormal(testCase)
            [frame,valid]=msp.NavigationFrame.basis([10;0;0],[-2;0;0]);
            testCase.verifyEqual(valid,[true true false]);
            testCase.verifyEqual(frame,[-1 1 0;0 0 0;0 0 0]);
            [frame,valid]=msp.NavigationFrame.basis([0;0;10],zeros(3,1));
            testCase.verifyEqual(valid,[false true false]);
            testCase.verifyEqual(frame(:,2),[0;0;1]);
            testCase.verifyEqual(frame(:,[1 3]),zeros(3,2));
        end

        function atmosphereUsesSurfaceVelocityAndRestSuppressesNoise(testCase)
            world=msp.defaultWorld();
            r=[world.Radius+1000;0;0];
            wind=cross([0;0;world.RotationRate],r);
            snapshot=struct('World',world,'State',struct('r',r,'v',wind+[0;0;100]));
            [frame,valid]=msp.NavigationFrame.directions(snapshot);
            testCase.verifyEqual(frame(:,1),[0;0;1],'AbsTol',1e-12);
            testCase.verifyTrue(all(valid));
            snapshot.State.v=wind+[.01;0;0];
            [frame,valid]=msp.NavigationFrame.directions(snapshot);
            testCase.verifyEqual(valid,[false true false]);
            testCase.verifyEqual(frame(:,2),[1;0;0]);
            snapshot.State.r=[world.Radius+world.AtmosphereHeight+1000;0;0];
            snapshot.State.v=[0;100;20];
            frame=msp.NavigationFrame.directions(snapshot);
            testCase.verifyEqual(frame(:,1),[0;100;20]/norm([0;100;20]),'AbsTol',1e-12);
        end

        function sixSymbolsUseTheCorrectHemisphere(testCase)
            [instruments,fig,snapshot]=testCase.scene();
            snapshot.State.q=[1;0;0;0];
            snapshot.State.r=[snapshot.World.Radius+65000;0;0];
            snapshot.State.v=[100;200;300];
            instruments.update(snapshot);
            front=["prograde","antiradial","normal"];
            back=["retrograde","radial","antinormal"];
            for tag=front, testCase.verifyMarker(fig,tag,true); end
            for tag=back, testCase.verifyMarker(fig,tag,false); end
            % A half-turn around body/world Y reverses all Z signs.
            snapshot.State.q=[0;0;1;0];
            instruments.update(snapshot);
            for tag=front, testCase.verifyMarker(fig,tag,false); end
            for tag=back, testCase.verifyMarker(fig,tag,true); end
        end

        function nodeBehindUsesRimCueRatherThanFalseFrontDiamond(testCase)
            [instruments,fig,snapshot]=testCase.scene();
            snapshot.State.q=[1;0;0;0];
            instruments.update(snapshot,[0;0;1]);
            testCase.verifyMarker(fig,'maneuver',true);
            testCase.verifyMarker(fig,'maneuver-behind',false);
            marker=findall(fig,'Tag','maneuver');
            testCase.verifyLessThan(max(abs(marker.XData),[],'omitnan'),.1);
            testCase.verifyLessThan(max(abs(marker.YData),[],'omitnan'),.1);
            instruments.update(snapshot,[-.1;.2;-1]);
            testCase.verifyMarker(fig,'maneuver',false);
            testCase.verifyMarker(fig,'maneuver-behind',true);
            cue=findall(fig,'Tag','maneuver-behind');
            testCase.verifyTrue(all(cue.XData<0));
            testCase.verifyTrue(all(cue.YData>0));
            instruments.update(snapshot);
            testCase.verifyMarker(fig,'maneuver',false);
            testCase.verifyMarker(fig,'maneuver-behind',false);
        end

        function restingOnRotatingSurfaceKeepsOnlyRadialDirections(testCase)
            [instruments,fig,snapshot]=testCase.scene();
            snapshot.State.r=[snapshot.World.Radius;0;0];
            snapshot.State.v=cross([0;0;snapshot.World.RotationRate],snapshot.State.r);
            snapshot.State.q=[.5;.5;.5;.5];
            instruments.update(snapshot);
            for tag=["prograde","retrograde","normal","antinormal","antiradial"]
                testCase.verifyMarker(fig,tag,false);
            end
            testCase.verifyMarker(fig,'radial',true);
        end
    end

    methods (Access=private)
        function [instruments,fig,snapshot]=scene(testCase)
            fig=uifigure('Visible','off');
            testCase.addTeardown(@()delete(fig));
            grid=uigridlayout(fig,[1 1]);
            instruments=msp.FlightInstruments(uiaxes(grid));
            sim=msp.Simulation(); sim.loadScenario('orbit');
            snapshot=sim.snapshot();
        end

        function verifyMarker(testCase,fig,tag,shown)
            marker=findall(fig,'Tag',tag);
            testCase.assertNumElements(marker,1);
            visible=isfinite(marker.XData)&isfinite(marker.YData);
            testCase.verifyEqual(any(visible),shown);
            if shown
                radius=marker.XData(visible).^2+marker.YData(visible).^2;
                testCase.verifyLessThanOrEqual(max(radius),1+1e-12);
            end
        end
    end
end
