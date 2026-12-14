classdef TestFlightDeckPanel < matlab.unittest.TestCase
    methods (TestClassSetup)
        function projectPath(testCase)
            root=fileparts(fileparts(fileparts(mfilename('fullpath'))));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(root));
        end
    end
    methods (Test)
        function switchingModesPreservesTheExistingManeuverControls(testCase)
            [deck,fig,orbit,heading,value,planner]=testCase.deck();
            originalChildren=orbit.Children;
            modeSwitch=deck.ModeSwitch;
            testCase.verifyEqual(deck.getMode(),"orbit");
            testCase.verifyEqual(string(modeSwitch.Items),["轨道","着陆"]);
            testCase.verifyEqual(string(orbit.Visible),"on");
            testCase.verifyEqual(string(heading.Visible),"off");
            testCase.verifyEqual(string(deck.LandingGrid.Visible),"off");
            testCase.verifyEqual(deck.LandingGrid.Layout.Row,orbit.Layout.Row);
            testCase.verifyEqual(deck.LandingGrid.Layout.Column,orbit.Layout.Column);
            testCase.verifyEmpty(findall(fig,'Type','uitab'));
            modeSwitch.Value='landing';
            modeSwitch.ValueChangedFcn(modeSwitch,[]);
            testCase.verifyEqual(string(getappdata(fig,'lastAction')),"deck-mode");
            testCase.verifyEqual(deck.getMode(),"landing");
            testCase.verifyEqual(string(orbit.Visible),"off");
            testCase.verifyEqual(string(deck.LandingGrid.Visible),"on");
            testCase.verifyEqual(deck.Root.RowHeight{orbit.Layout.Row},'1x', ...
                'Hiding the orbit deck must not collapse its axis canvas.');
            deck.setMode(false);
            testCase.verifyEqual(string(modeSwitch.Value),"orbit");
            testCase.verifyEqual(orbit.Children,originalChildren);
            testCase.verifyEqual(string(value.Text),"T−60.0 s");
            testCase.verifyEqual(string(orbit.Visible),"on");
            delete(deck);
            testCase.verifyTrue(isgraphics(orbit));
            testCase.verifyEqual(string(heading.Visible),"on");
            testCase.verifyEqual(orbit.RowHeight,{20,30,28,24,'1x',28});
            testCase.verifyEqual(planner.Parent,orbit);
            testCase.verifyEqual(planner.Layout.Row,6);
            testCase.verifyEqual(planner.Layout.Column,[1 2]);
        end

        function plannerAndSwitchStayTogetherInEitherMode(testCase)
            [deck,fig,~,~,~,planner]=testCase.deck();
            modeSwitch=deck.ModeSwitch;
            footer=planner.Parent;
            testCase.verifyEqual(modeSwitch.Parent,footer);
            testCase.verifyEqual(footer.Parent,deck.Root);
            testCase.verifyEqual(footer.Layout.Row,2);
            testCase.verifyEqual(planner.Layout.Column,1);
            testCase.verifyEqual(modeSwitch.Layout.Column,2);
            for mode=["landing","orbit"]
                modeSwitch.Value=char(mode);
                modeSwitch.ValueChangedFcn(modeSwitch,[]);
                testCase.verifyEqual(deck.getMode(),mode);
                testCase.verifyEqual(string(footer.Visible),"on");
                planner.ButtonPushedFcn(planner,[]);
                testCase.verifyEqual(string(getappdata(fig,'lastAction')),"plan-open");
            end
        end

        function landingNumbersUseTheMovingBodiesRotatingSurface(testCase)
            [deck,~,~,~,~]=testCase.deck();
            world=msp.WorldDefinition.flightWorld(loadTestSystem());
            sim=msp.Simulation(world,msp.LandingModule.install()); sim.loadScenario('orbit');
            saved=sim.exportState(); saved.State.t=123;
            frame=msp.ReferenceFrame.describe(world,saved.State.t,saved.State.r,saved.State.v,'lith');
            saved.State.r=frame.Center+[frame.World.Radius+80;0;0];
            frame=msp.ReferenceFrame.describe(world,saved.State.t,saved.State.r,saved.State.v,'lith');
            saved.State.v=frame.AirVelocity+[-12;5;0]; saved.State.referenceBodyId="lith";
            sim.importState(saved); before=sim.exportState();
            deck.setMode(true); deck.update(sim.snapshot());
            testCase.verifyEqual(string(deck.ReferenceLabel.Text),frame.Name);
            testCase.verifyEqual(string(deck.Values.Altitude.Text),"80.0 m");
            testCase.verifyEqual(string(deck.Values.VerticalSpeed.Text),"-12.0 m/s");
            testCase.verifyEqual(string(deck.Values.HorizontalSpeed.Text),"5.0 m/s");
            testCase.verifyEqual(string(deck.Values.SurfaceSpeed.Text),"13.0 m/s");
            testCase.verifyEqual(sim.exportState(),before);
            handles=deck.LandingGrid.Children;
            deck.update(sim.snapshot());
            testCase.verifyEqual(deck.LandingGrid.Children,handles);
        end

        function depletedPropulsionKeepsReadoutsFiniteAndFitsTheDeck(testCase)
            [deck,fig,~,~,~]=testCase.deck();
            sim=msp.Simulation(msp.defaultWorld(),msp.LandingModule.install()); sim.loadScenario('orbit');
            saved=sim.exportState(); saved.State.fuel(2)=0; sim.importState(saved);
            deck.setMode(true); deck.update(sim.snapshot());
            testCase.verifyEqual(string(deck.Values.MaxTWR.Text),"0.00");
            testCase.verifyEqual(string(deck.Values.BrakeMargin.Text),"—");
            testCase.verifyEqual(string(deck.StateLabel.Text),"当前级无可用主推力");
            % The native browser completes its first layout asynchronously.
            % Measure real component bounds after its geometry arrives.
            fig.Visible='on';
            valueNames=fieldnames(deck.Values);
            valueBounds=zeros(numel(valueNames),4);
            started=tic;
            while true
                drawnow;
                rootBounds=getpixelposition(deck.Root,true);
                landingBounds=getpixelposition(deck.LandingGrid,true);
                for k=1:numel(valueNames)
                    valueBounds(k,:)=getpixelposition(deck.Values.(valueNames{k}),true);
                end
                materialized=rootBounds(3)>150 && landingBounds(3)>150 && ...
                    all(valueBounds(:,3)>70 & valueBounds(:,4)>15);
                if materialized || toc(started)>=5, break; end
                pause(.03);
            end
            testCase.assertGreaterThan(rootBounds(3),150, ...
                'The flight deck did not occupy the visible test viewport.');
            testCase.assertGreaterThan(landingBounds(3),150, ...
                'The landing grid did not materialize inside the flight deck.');
            for k=1:numel(valueNames)
                bounds=valueBounds(k,:);
                testCase.verifyGreaterThan(bounds(3),70,'The numeric column became too narrow.');
                testCase.verifyGreaterThan(bounds(4),15);
                testCase.verifyGreaterThanOrEqual(bounds(2),0);
                testCase.verifyLessThanOrEqual(bounds(2)+bounds(4),fig.Position(4)+1);
            end
        end
    end
    methods (Access=private)
        function [deck,fig,orbit,heading,value,planner]=deck(testCase)
            fig=uifigure('Visible','off','Position',[100 100 180 260]);
            testCase.addTeardown(@()delete(fig));
            outer=uigridlayout(fig,[1 1],'RowHeight',{'1x'},'ColumnWidth',{'1x'}, ...
                'Padding',[0 0 0 0]);
            parent=uipanel(outer,'BorderType','none');
            parent.Layout.Row=1; parent.Layout.Column=1;
            orbit=uigridlayout(parent,[6 2],'ColumnWidth',{'1x',26}, ...
                'RowHeight',{20,30,28,24,'1x',28},'Padding',[4 8 4 8],'RowSpacing',5);
            heading=uilabel(orbit,'Text','机动引导'); heading.Layout.Row=1; heading.Layout.Column=[1 2];
            value=uilabel(orbit,'Text','T−60.0 s'); value.Layout.Row=2; value.Layout.Column=1;
            meter=uiaxes(orbit,'Tag','retained-maneuver-meter');
            meter.Layout.Row=[2 5]; meter.Layout.Column=2;
            planner=uibutton(orbit,'Text','机动规划','Tag','plan-open', ...
                'ButtonPushedFcn',@(~,~)setappdata(fig,'lastAction','plan-open'));
            planner.Layout.Row=6; planner.Layout.Column=[1 2];
            deck=msp.FlightDeckPanel(parent,orbit,@(action)setappdata(fig,'lastAction',action),planner);
            testCase.addTeardown(@()delete(deck));
        end
    end
end
