classdef TestTelemetryPanel < matlab.unittest.TestCase
    methods (TestClassSetup)
        function projectPath(testCase)
            root=fileparts(fileparts(fileparts(mfilename('fullpath'))));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(root));
        end
    end
    methods (Test)
        function oneSampleIntervalCanCrossBothPressureLimits(testCase)
            [panel,app,s]=testCase.makePanel();
            s.Telemetry.dynamicPressure=25000; panel.update(s);
            s.State.t=12; s.Telemetry.dynamicPressure=55000; panel.update(s);
            palette=msp.palette();
            ax=findobj(app.PressureValue.Parent.Parent,'Type','axes');
            amber=findobj(ax,'Type','line','Color',palette.warning);
            testCase.verifyEqual(amber.XData(isfinite(amber.XData)),[-8 -4],'AbsTol',1e-10);
            testCase.verifyEqual(amber.YData(isfinite(amber.YData)),[35 45],'AbsTol',1e-10);
            testCase.verifyEqual(app.PressureValue.FontColor,palette.error);
            s.State.t=13; s.Telemetry.dynamicPressure=35000; panel.update(s);
            testCase.verifyEqual(app.PressureValue.FontColor,palette.warning);
        end

        function descentLimitsFollowBrakingCapacityAndDisappearInOrbit(testCase)
            [panel,app,s]=testCase.makePanel();
            normal=app.VerticalValue.FontColor; palette=msp.palette();
            w=s.Reference.World; gravity=w.Mu/w.Radius^2;
            s.Craft.Thrust1=s.Telemetry.mass*(gravity+1)/.75;
            s.State.phase="flight"; s.Telemetry.altitude=200;
            s.Telemetry.periapsis=-1; s.Telemetry.verticalSpeed=30;
            panel.update(s);
            ax=findobj(app.VerticalValue.Parent.Parent,'Type','axes');
            lines=findobj(ax,'Type','constantline','Visible','on');
            testCase.verifyEqual(sort([lines.Value]),[-20 -12],'AbsTol',1e-8);
            testCase.verifyEqual(app.VerticalValue.FontColor,normal);
            s.State.t=10; s.Telemetry.verticalSpeed=-30; panel.update(s);
            amber=findobj(ax,'Type','line','Color',palette.warning);
            testCase.verifyEqual(amber.YData(isfinite(amber.YData)),[-12 -20],'AbsTol',1e-8);
            testCase.verifyEqual(app.VerticalValue.FontColor,palette.error);
            s.State.t=11; s.Telemetry.altitude=50; panel.update(s);
            testCase.verifyEqual(sort([lines.Value]),[-10 -6],'AbsTol',1e-8);
            s.State.t=12; s.Telemetry.periapsis=w.AtmosphereHeight+100;
            s.Telemetry.apoapsis=s.Telemetry.periapsis+100;
            panel.update(s);
            testCase.verifyEmpty(findobj(ax,'Type','constantline','Visible','on'));
            testCase.verifyEqual(app.VerticalValue.FontColor,normal);
        end
    end
    methods (Access=private)
        function [panel,app,s]=makePanel(testCase)
            fig=uifigure('Visible','off','Theme','dark');
            testCase.addTeardown(@()delete(fig));
            app.DeckGrid=uigridlayout(fig);
            app.ReadoutGrid=uigridlayout(app.DeckGrid);
            app.CameraGrid=uigridlayout(app.ReadoutGrid);
            for name=["Altitude","Speed","Vertical","Pressure"]
                app.(name+"Caption")=uilabel(app.ReadoutGrid);
                app.(name+"Value")=uilabel(app.ReadoutGrid);
            end
            panel=msp.TelemetryPanel(app);
            sim=msp.Simulation(); s=sim.snapshot();
        end
    end
end
