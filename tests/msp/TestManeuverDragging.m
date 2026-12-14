classdef TestManeuverDragging < matlab.unittest.TestCase
    %TESTMANEUVERDRAGGING Ray/axis delta-v edits without graphics or flight state.
    methods (TestClassSetup)
        function addProjectPath(testCase)
            root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(root));
        end
    end

    methods (Test)
        function closestPointRecoversTheThreeDimensionalAxisParameter(testCase)
            node = [.2;-.4;.6]; axis = [1;2;3]; axis = axis/norm(axis);
            origin = [6;-4;5];
            for expected = [-.7 0 .12 1.4]
                direction = node+expected*axis-origin;
                [actual,valid] = msp.ManeuverDrag.axisParameter(node,axis,origin,direction);
                testCase.verifyTrue(valid);
                testCase.verifyEqual(actual,expected,'AbsTol',1e-12);
            end
        end

        function outwardDragChangesOnlyTheSelectedSignedComponent(testCase)
            node = [.2;.3;.4]; origin = [4;5;8]; components = [20;-10;40];
            for component = 1:3
                for directionSign = [-1 1]
                    axis = zeros(3,1); axis(component) = directionSign;
                    capture = msp.ManeuverDrag.begin(node,axis,component,directionSign, ...
                        components,origin,node+.12*axis-origin,[100 100],100);
                    actual = msp.ManeuverDrag.update(capture,origin,node+.32*axis-origin,[150 130]);
                    expected = components; expected(component) = expected(component)+directionSign*20;
                    testCase.verifyEqual(actual,expected,'AbsTol',1e-11);
                end
            end
        end

        function rotatingCameraAndNodeTogetherPreservesTheDeltaVEdit(testCase)
            rotation = [cos(.7) -sin(.7) 0;sin(.7) cos(.7) 0;0 0 1] * ...
                [1 0 0;0 cos(.4) -sin(.4);0 sin(.4) cos(.4)];
            node = [.2;.3;.4]; axis = [0;1;0]; origin = [4;5;8];
            initial = node+.12*axis-origin; final = node+.48*axis-origin;
            components = [20;30;40];
            a = msp.ManeuverDrag.begin(node,axis,2,1,components,origin,initial,[1 1],400);
            b = msp.ManeuverDrag.begin(rotation*node,rotation*axis,2,1,components, ...
                rotation*origin,rotation*initial,[1 1],400);
            testCase.verifyEqual(msp.ManeuverDrag.update(a,origin,final,[2 2]), ...
                msp.ManeuverDrag.update(b,rotation*origin,rotation*final,[2 2]),'AbsTol',1e-10);
        end

        function nearParallelAxisUsesStableSignedVerticalFallback(testCase)
            node = zeros(3,1); origin = [0;0;10]; ray = [0;0;-1];
            for directionSign = [-1 1]
                capture = msp.ManeuverDrag.begin(node,directionSign*[0;0;1],3,directionSign, ...
                    [2;3;4],origin,ray,[100 100],100);
                testCase.verifyTrue(capture.UseScreenDelta);
                actual = msp.ManeuverDrag.update(capture,origin,ray,[300 120]);
                testCase.verifyEqual(actual,[2;3;4+directionSign*5],'AbsTol',1e-12);
            end
        end

        function componentLimitsDoNotAlterTheOtherAxes(testCase)
            origin = [0;0;10]; node = zeros(3,1);
            for directionSign = [-1 1]
                axis = directionSign*[1;0;0];
                capture = msp.ManeuverDrag.begin(node,axis,1,directionSign, ...
                    [0;1500;-1800],origin,.12*axis-origin,[0 0],1000);
                actual = msp.ManeuverDrag.update(capture,origin,5*axis-origin,[1000 0]);
                testCase.verifyEqual(actual,[2000*directionSign;1500;-1800]);
            end
        end

        function invalidOrNewlyParallelRayDoesNotProduceAnUnboundedEdit(testCase)
            origin = [0;0;10]; node = zeros(3,1); axis = [1;0;0];
            capture = msp.ManeuverDrag.begin(node,axis,1,1,[0;0;0], ...
                origin,.12*axis-origin,[0 0],100);
            testCase.verifyEmpty(msp.ManeuverDrag.update(capture,origin,axis,[1 1]));
            testCase.verifyEmpty(msp.ManeuverDrag.update(capture,origin,[nan;0;1],[1 1]));
            testCase.verifyEmpty(msp.ManeuverDrag.begin(node,axis,4,1,[0;0;0], ...
                origin,.12*axis-origin,[0 0],100));
        end
    end
end
