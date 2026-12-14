classdef TestHistoryTrail < matlab.unittest.TestCase
    methods (TestClassSetup)
        function projectPath(testCase)
            root=fileparts(fileparts(fileparts(mfilename('fullpath'))));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(root));
        end
    end
    methods (Test)
        function opacityFadesByAgeAndPastCannotReceiveClicks(testCase)
            fig=uifigure('Visible','off'); testCase.addTeardown(@()delete(fig));
            ax=uiaxes(fig); trail=msp.HistoryTrail(ax,[.3 .86 .95],'history-test');
            times=0:10; points=[times;times.^2;zeros(size(times))];
            trail.update(points,times,10,8);
            graphic=trail.Graphic;
            testCase.verifyEqual(graphic.UserData.Times,2:10);
            opacity=graphic.FaceVertexAlphaData;
            testCase.verifyEqual(opacity(1),0,'AbsTol',1e-12);
            testCase.verifyGreaterThan(opacity(end),.5);
            testCase.verifyTrue(all(diff(opacity)>0));
            testCase.verifyEqual(string(graphic.EdgeAlpha),"interp");
            testCase.verifyEqual(string(graphic.PickableParts),"none");
            testCase.verifyEqual(string(graphic.HitTest),"off");
            testCase.verifyEqual(graphic.Vertices,points(:,3:end)');
            testCase.verifyEqual(size(graphic.Faces,1),8);
        end
        function oldAndFutureSamplesAreClippedAndShortHistoryClears(testCase)
            fig=uifigure('Visible','off'); testCase.addTeardown(@()delete(fig));
            trail=msp.HistoryTrail(uiaxes(fig),[1 .5 .2],'history-test');
            times=0:10; points=[times;zeros(2,11)];
            trail.update(points,times,5,3);
            testCase.verifyEqual(trail.Graphic.UserData.Times,2:5);
            trail.update(points,times,50,3);
            testCase.verifyEqual(string(trail.Graphic.Visible),"off");
            trail.update(points(:,1),0,0,30);
            testCase.verifyEqual(string(trail.Graphic.Visible),"off");
        end
    end
end
