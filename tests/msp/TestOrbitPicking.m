classdef TestOrbitPicking < matlab.unittest.TestCase
    methods (TestClassSetup)
        function projectPath(testCase)
            root=fileparts(fileparts(fileparts(mfilename('fullpath'))));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(root));
        end
    end
    methods (Test)
        function figurePixelOriginAndThresholdAreRespected(testCase)
            [camera,viewport]=testCase.camera();
            points=[-1 1;0 0;0 0]; times=[10 20];
            mouse=[410;320];
            [epoch,position,hit,distance]=msp.OrbitPicking.pick(points,times,mouse,camera,viewport,1,12);
            testCase.verifyTrue(hit); testCase.verifyEqual(epoch,15,'AbsTol',1e-12);
            testCase.verifyEqual(position,zeros(3,1),'AbsTol',1e-12);
            testCase.verifyEqual(distance,0,'AbsTol',1e-12);
            [epoch,~,hit]=msp.OrbitPicking.pick(points,times,mouse+[0;13],camera,viewport,1,12);
            testCase.verifyFalse(hit); testCase.verifyTrue(isnan(epoch));
        end

        function perspectiveInterpolationMatchesSelectedWorldPoint(testCase)
            [camera,viewport]=testCase.camera();
            points=[0 10;0 0;0 -10]; pixels=msp.OrbitPicking.project(points,camera,viewport);
            mouse=mean(pixels,2);
            [epoch,position,hit]=msp.OrbitPicking.pick(points,[0 10],mouse,camera,viewport,.01,1);
            testCase.verifyTrue(hit);
            testCase.verifyEqual(epoch,10/3,'AbsTol',1e-12);
            testCase.verifyEqual(position,[10;0;-10]/3,'AbsTol',1e-12);
            testCase.verifyEqual(msp.OrbitPicking.project(position,camera,viewport),mouse,'AbsTol',1e-12);
        end

        function cameraRayIsTheInverseOfPerspectiveProjection(testCase)
            [camera,~]=testCase.camera();
            camera.Position=[7 -11 5]; camera.Target=[1 2 -.5]; camera.UpVector=[.1 .2 1];
            viewport=[135 74 973 411];
            pixels=[viewport(1:2)'+viewport(3:4)'/2, ...
                [viewport(1)+17;viewport(2)+29], ...
                [viewport(1)+viewport(3)-9;viewport(2)+viewport(4)-11]];
            for mouse=pixels
                [origin,direction]=msp.OrbitPicking.ray(mouse,camera,viewport);
                testCase.verifyEqual(origin,camera.Position');
                testCase.verifyEqual(norm(direction),1,'AbsTol',1e-12);
                points=origin+direction*[.1 1 1000];
                [projected,depth]=msp.OrbitPicking.project(points,camera,viewport);
                testCase.verifyGreaterThan(min(depth),0);
                testCase.verifyEqual(projected,repmat(mouse,1,3),'AbsTol',1e-9);
            end
            points=[1 2 3;2 3 -1;-.5 1 0];
            projected=msp.OrbitPicking.project(points,camera,viewport);
            for k=1:size(points,2)
                [origin,direction]=msp.OrbitPicking.ray(projected(:,k),camera,viewport);
                expected=points(:,k)-origin; expected=expected/norm(expected);
                testCase.verifyEqual(direction,expected,'AbsTol',1e-12);
            end
        end

        function futureClippingNeverOffersElapsedOrbit(testCase)
            [camera,viewport]=testCase.camera();
            points=[0 10;0 0;0 0];
            mouse=msp.OrbitPicking.project([1;0;0],camera,viewport);
            [epoch,position,hit]=msp.OrbitPicking.pick(points,[0 100],mouse,camera,viewport,25,Inf);
            testCase.verifyTrue(hit); testCase.verifyEqual(epoch,25,'AbsTol',1e-12);
            testCase.verifyEqual(position,[2.5;0;0],'AbsTol',1e-12);
            [~,~,hit]=msp.OrbitPicking.pick(points,[0 100],mouse,camera,viewport,101,Inf);
            testCase.verifyFalse(hit);
        end

        function behindCameraAndBrokenSegmentsCannotBePicked(testCase)
            [camera,viewport]=testCase.camera(); mouse=[410;320];
            [~,~,hit]=msp.OrbitPicking.pick([-1 1;0 0;20 20],[1 2],mouse,camera,viewport,0,Inf);
            testCase.verifyFalse(hit);
            points=[-1 nan 1;0 nan 0;0 nan 0];
            [~,~,hit]=msp.OrbitPicking.pick(points,[1 2 3],mouse,camera,viewport,0,Inf);
            testCase.verifyFalse(hit);
        end

        function bothTimeBoundsClipPhysicalSegmentsBeforeProjection(testCase)
            [camera,viewport]=testCase.camera();
            points=[0 10;0 0;0 -10]; times=[0 100];
            expected=[4;0;-4]; mouse=msp.OrbitPicking.project(expected,camera,viewport);
            [epoch,position,hit]=msp.OrbitPicking.pickBounded(points,times,mouse,camera,viewport,20,60,1);
            testCase.verifyTrue(hit); testCase.verifyEqual(epoch,40,'AbsTol',1e-11);
            testCase.verifyEqual(position,expected,'AbsTol',1e-12);
            beyond=msp.OrbitPicking.project([9;0;-9],camera,viewport);
            [~,~,hit]=msp.OrbitPicking.pickBounded(points,times,beyond,camera,viewport,20,60,1);
            testCase.verifyFalse(hit);
            [epoch,position,hit]=msp.OrbitPicking.pickBounded(points,times,beyond,camera,viewport,20,60,Inf);
            testCase.verifyTrue(hit); testCase.verifyEqual(epoch,60,'AbsTol',1e-12);
            testCase.verifyEqual(position,[6;0;-6],'AbsTol',1e-12);
        end

        function closedOrMismatchedRangesHaveNoSelectablePolyline(testCase)
            [camera,viewport]=testCase.camera(); points=[0 10;0 0;0 0];
            [~,~,hit]=msp.OrbitPicking.pickBounded(points,[0 100],[410;320],camera,viewport,60,40,Inf);
            testCase.verifyFalse(hit);
            [~,~,hit]=msp.OrbitPicking.pickBounded(points,[0 50 100],[410;320],camera,viewport,0,100,Inf);
            testCase.verifyFalse(hit);
        end

        function crossingSelectsEarliestFuturePassDeterministically(testCase)
            [camera,viewport]=testCase.camera();
            points=[-1 1 nan 0 0;0 0 nan -1 1;0 0 nan 0 0];
            [epoch,~,hit]=msp.OrbitPicking.pick(points,[10 20 25 30 40],[410;320],camera,viewport,1,1);
            testCase.verifyTrue(hit); testCase.verifyEqual(epoch,15,'AbsTol',1e-12);
            [epoch,~,hit]=msp.OrbitPicking.pick(points,[10 20 25 30 40],[410;320],camera,viewport,26,1);
            testCase.verifyTrue(hit); testCase.verifyEqual(epoch,35,'AbsTol',1e-12);
        end
    end
    methods (Static,Access=private)
        function [camera,viewport]=camera()
            camera=struct('Position',[0 0 10],'Target',[0 0 0], ...
                'UpVector',[0 1 0],'ViewAngle',60);
            viewport=[10 20 800 600];
        end
    end
end
