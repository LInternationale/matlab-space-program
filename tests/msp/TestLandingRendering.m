classdef TestLandingRendering < matlab.unittest.TestCase
    methods (TestClassSetup)
        function projectPath(testCase)
            root=fileparts(fileparts(fileparts(mfilename('fullpath'))));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(root));
        end
    end
    methods (Test)
        function legsMeetPhysicalSurfaceAndStageSeparationRestoresCapsule(testCase)
            [renderer,fig,snapshot]=testCase.scene('lith',0);
            renderer.update(snapshot,'flight','chase');
            body=findall(fig,'Tag','msp-lander-body'); feet=findall(body,'Tag','msp-lander-foot');
            testCase.assertNumElements(feet,4);
            testCase.verifyEqual(string(body.Visible),"on");
            rocket=findall(fig,'Tag','msp-rocket-body');
            for foot=feet'
                vertices=[foot.XData(:)';foot.YData(:)';foot.ZData(:)';ones(1,numel(foot.XData))];
                local=rocket.Matrix*body.Matrix*vertices;
                testCase.verifyEqual(local(3,:),.03*ones(1,numel(foot.XData)),'AbsTol',1e-10);
            end
            snapshot.State.stage=3; snapshot.State.chute=false;
            renderer.update(snapshot,'flight','chase');
            testCase.verifyEqual(string(body.Visible),"off");
            cue=findall(fig,'Tag','msp-landing-surface-cues');
            testCase.verifyEqual(string(cue.Visible),"off");
            testCase.verifyEqual(rocket.Matrix(3,4),-17,'AbsTol',1e-10);
        end

        function groundReferencesFollowCurrentBodyAndRebuildAfterDeletion(testCase)
            [renderer,fig,snapshot]=testCase.scene('vela',20);
            renderer.update(snapshot,'flight','chase');
            grid=findall(fig,'Tag','msp-landing-ground-grid');
            testCase.verifyEqual(string(grid.Parent.Visible),"on");
            reference=snapshot.Reference; w=reference.World;
            basis=msp.WorldSurface.localBasis(reference.Position,w,snapshot.State.t);
            local=[grid.XData;grid.YData;grid.ZData]; valid=all(isfinite(local),1);
            physical=reference.Position+basis*local(:,valid);
            testCase.verifyEqual(vecnorm(physical,2,1), ...
                (w.Radius+.045)*ones(1,nnz(valid)),'AbsTol',1e-8);
            fixed=msp.WorldSurface.rotation(w,snapshot.State.t)'*physical;
            snapshot.State.t=snapshot.State.t+2;
            rotation=msp.WorldSurface.rotation(w,snapshot.State.t);
            moved=rotation*msp.WorldSurface.rotation(w,snapshot.State.t-2)'*reference.Position;
            snapshot.State.r=reference.Center+moved;
            snapshot.Reference.Position=moved;
            renderer.update(snapshot,'flight','chase');
            testCase.verifyEqual(findall(fig,'Tag','msp-landing-ground-grid'),grid);
            basis=msp.WorldSurface.localBasis(moved,w,snapshot.State.t);
            local=[grid.XData;grid.YData;grid.ZData];
            testCase.verifyEqual(rotation'*(moved+basis*local(:,valid)),fixed,'AbsTol',1e-7);
            delete(grid.Parent); delete(findall(fig,'Tag','msp-lander-body'));
            renderer.update(snapshot,'flight','chase');
            testCase.verifyNumElements(findall(fig,'Tag','msp-landing-ground-grid'),1);
            testCase.verifyNumElements(findall(fig,'Tag','msp-lander-foot'),4);
        end
    end
    methods (Access=private)
        function [renderer,fig,snapshot]=scene(testCase,bodyId,altitude)
            world=msp.WorldDefinition.flightWorld(loadTestSystem());
            sim=msp.Simulation(world,msp.LandingModule.install()); sim.loadScenario('orbit');
            saved=sim.exportState();
            ref=msp.ReferenceFrame.describe(world,0,saved.State.r,saved.State.v,bodyId);
            saved.State.r=ref.Center+[ref.World.Radius+altitude;0;0];
            saved.State.referenceBodyId=string(bodyId);
            saved.State.q=[sqrt(.5);0;sqrt(.5);0]; saved.State.holdQ=saved.State.q;
            sim.importState(saved); snapshot=sim.snapshot();
            fig=uifigure('Visible','off'); testCase.addTeardown(@()delete(fig));
            layout=uigridlayout(fig,[1 1]); renderer=msp.SceneRenderer(uiaxes(layout));
            testCase.addTeardown(@()delete(renderer));
        end
    end
end
