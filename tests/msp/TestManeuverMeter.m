classdef TestManeuverMeter < matlab.unittest.TestCase
    %TESTMANEUVERMETER Progress is bounded and existing graphics are reused.
    methods (TestClassSetup)
        function addProjectPath(testCase)
            root=fileparts(fileparts(fileparts(mfilename('fullpath'))));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(root));
        end
    end

    methods (Test)
        function boundedProgressAndInactiveState(testCase)
            [meter,fig]=testCase.scene();
            fill=findall(fig,'Tag','msp-dv-progress-fill');
            percent=findall(fig,'Tag','msp-dv-progress-percent');
            meter.update(-2,true);
            testCase.verifyEqual(max(fill.YData)-min(fill.YData),0);
            testCase.verifyEqual(string(percent.String),"0%");
            meter.update(2,true);
            fullHeight=max(fill.YData)-min(fill.YData);
            testCase.verifyGreaterThan(fullHeight,0);
            testCase.verifyEqual(string(percent.String),"100%");
            meter.update(.5,true);
            testCase.verifyEqual(max(fill.YData)-min(fill.YData),fullHeight/2,'AbsTol',1e-12);
            testCase.verifyEqual(string(percent.String),"50%");
            meter.update(.8,false);
            testCase.verifyEqual(max(fill.YData)-min(fill.YData),0);
            testCase.verifyEqual(string(percent.String),"—");
            meter.update(NaN,true);
            testCase.verifyTrue(all(isfinite(fill.YData)));
            testCase.verifyEqual(string(percent.String),"—");
        end

        function repeatedUpdatesReuseGraphicHandles(testCase)
            [meter,fig]=testCase.scene();
            ax=findall(fig,'Type','axes');
            ax.Parent.ColumnWidth={26};
            drawnow;
            testCase.verifyGreaterThan(ax.InnerPosition(3),20, ...
                'Hidden tick labels must not consume the narrow progress bar.');
            fill=findall(fig,'Tag','msp-dv-progress-fill');
            count=numel(findall(fig));
            for fraction=[0 .2 .8 .4 1]
                meter.update(fraction,true);
            end
            testCase.verifyEqual(findall(fig,'Tag','msp-dv-progress-fill'),fill);
            testCase.verifyEqual(numel(findall(fig)),count);
            colors=msp.palette();
            testCase.verifyEqual(fill.FaceColor,colors.primary,'AbsTol',1e-12);
            meter.update(.4,true);
            testCase.verifyEqual(fill.FaceColor,colors.warning,'AbsTol',1e-12);
        end
    end

    methods (Access=private)
        function [meter,fig]=scene(testCase)
            fig=uifigure('Visible','off');
            testCase.addTeardown(@()delete(fig));
            grid=uigridlayout(fig,[1 1]);
            meter=msp.ManeuverMeter(uiaxes(grid));
        end
    end
end
