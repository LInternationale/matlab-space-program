classdef TestPayloadFairing < matlab.unittest.TestCase
    methods (TestClassSetup)
        function projectPath(testCase)
            root=fileparts(fileparts(fileparts(mfilename('fullpath'))));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(root));
        end
    end
    methods (Test)
        function jettisonDropsOnlyShellMassAndKeepsPhysicalMotion(testCase)
            sim=msp.Simulation(msp.defaultWorld(),msp.LandingModule.install());
            initial=sim.snapshot(); sim.jettisonFairing();
            testCase.verifyFalse(sim.State.fairingJettisoned);
            sim.launch(); sim.step(.1,struct('throttle',1,'sas','ascent'));
            before=sim.snapshot(); testCase.assertEqual(sim.State.phase,"flight");
            sim.jettisonFairing(); after=sim.snapshot();
            testCase.verifyEqual(before.Telemetry.mass-after.Telemetry.mass,sim.Craft.Fairing.Mass,'AbsTol',1e-10);
            for name=["r","v","q","omega","fuel","rcsFuel","engineDeltaV"]
                testCase.verifyEqual(after.State.(name),before.State.(name));
            end
            testCase.verifyGreaterThan(after.Telemetry.deltaV,before.Telemetry.deltaV);
            sim.jettisonFairing(); repeated=sim.telemetry(); testCase.verifyEqual(repeated.mass,after.Telemetry.mass);
            bare=initial.Craft; bare=rmfield(bare,'Fairing'); bareSim=msp.Simulation(initial.World,bare);
            bareTelemetry=bareSim.telemetry();
            testCase.verifyEqual(initial.Telemetry.mass-bareTelemetry.mass,80,'AbsTol',1e-10);
        end

        function attachedShellChangesAeroLoadsAndActualRotationalAcceleration(testCase)
            sim=testCase.attachedOrbit(); before=sim.exportState(); bare=before;
            before.State.rcsEnabled=false; bare.State.rcsEnabled=false; bare.State.fairingJettisoned=true;
            sim.importState(before); uncovered=msp.Simulation(); uncovered.importState(bare);
            coveredShape=msp.Aerodynamics.geometry(2,sim.Craft,sim.State);
            bareShape=msp.Aerodynamics.geometry(2,sim.Craft,uncovered.State);
            testCase.verifyGreaterThan(coveredShape.area,bareShape.area);
            coveredForce=msp.Aerodynamics.loads(2,sim.Craft,[10;0;50],zeros(3,1),1,0,sim.State);
            bareForce=msp.Aerodynamics.loads(2,sim.Craft,[10;0;50],zeros(3,1),1,0,uncovered.State);
            testCase.verifyGreaterThan(norm(coveredForce-bareForce),1);
            commands=struct('sas','manual','pitch',1,'throttle',0);
            sim.step(.01,commands); uncovered.step(.01,commands);
            testCase.verifyGreaterThan(norm(sim.State.omega),0);
            testCase.verifyLessThan(norm(sim.State.omega),norm(uncovered.State.omega));
        end

        function saveRestoreAndLegacySavesKeepDetachmentState(testCase)
            sim=testCase.attachedOrbit(); attached=sim.exportState();
            restored=msp.Simulation(); restored.importState(attached);
            testCase.verifyEqual(restored.exportState(),attached);
            sim.jettisonFairing(); detached=sim.exportState(); restored.importState(detached);
            testCase.verifyEqual(restored.exportState(),detached);
            old=attached; old.Craft=rmfield(old.Craft,'Fairing');
            old.State=rmfield(old.State,'fairingJettisoned'); restored.importState(old);
            testCase.verifyFalse(msp.PayloadFairing.attached(restored.Craft,restored.State));
            restoredTelemetry=restored.telemetry(); detachedTelemetry=sim.telemetry();
            testCase.verifyEqual(restoredTelemetry.mass,detachedTelemetry.mass,'AbsTol',1e-10);
            bad=attached; bad.State.fairingJettisoned=0;
            testCase.verifyError(@()restored.importState(bad),'msp:InvalidSnapshot');
            bad=attached; bad.Craft.Fairing.Radius=.1;
            testCase.verifyError(@()restored.importState(bad),'msp:InvalidFairing');
        end

        function burnBudgetIncludesAttachedShellAndTrainingStartsClear(testCase)
            sim=testCase.attachedOrbit(); snapshot=sim.snapshot();
            plan=msp.ManeuverPlanner.create(snapshot,0,[100;0;0]);
            expected=-snapshot.Telemetry.mass*expm1(-100/(sim.Craft.Isp2*9.80665));
            testCase.verifyEqual(plan.FuelRequired,expected,'AbsTol',1e-9);
            sim.jettisonFairing(); after=msp.ManeuverPlanner.create(sim.snapshot(),0,[100;0;0]);
            testCase.verifyLessThan(after.FuelRequired,plan.FuelRequired);
            sim.loadScenario('orbit'); testCase.verifyTrue(sim.State.fairingJettisoned);
            sim.loadScenario('return'); testCase.verifyTrue(sim.State.fairingJettisoned);
            sim.reset(); testCase.verifyFalse(sim.State.fairingJettisoned);
        end

        function nativeShellEnclosesPayloadAndJettisonRevealsSameLander(testCase)
            fig=uifigure('Visible','off'); testCase.addTeardown(@()delete(fig));
            grid=uigridlayout(fig,[1 1]); renderer=msp.SceneRenderer(uiaxes(grid));
            testCase.addTeardown(@()delete(renderer));
            sim=msp.Simulation(msp.defaultWorld(),msp.LandingModule.install());
            renderer.update(sim.snapshot(),'flight','chase');
            shell=findall(fig,'Tag','msp-payload-fairing'); lander=findall(fig,'Tag','msp-lander-body');
            testCase.verifyEqual(string(shell.Visible),"on");
            testCase.verifyEqual(string(lander.Visible),"on");
            testCase.verifyGreaterThan(sim.Craft.Fairing.Height,sim.Craft.Lander.Height);
            feet=findall(lander,'Tag','msp-lander-foot');
            for foot=feet'
                testCase.verifyLessThan(max(hypot(foot.XData,foot.YData)),sim.Craft.Fairing.Radius);
            end
            sim.launch(); sim.step(.1,struct('sas','ascent','throttle',1)); sim.jettisonFairing();
            renderer.update(sim.snapshot(),'flight','chase');
            testCase.verifyEqual(findall(fig,'Tag','msp-payload-fairing'),shell);
            testCase.verifyEqual(string(shell.Visible),"off");
            testCase.verifyEqual(findall(fig,'Tag','msp-lander-body'),lander);
            ordinary=msp.Simulation(); renderer.update(ordinary.snapshot(),'flight','chase');
            testCase.verifyEqual(string(shell.Visible),"off");
            testCase.verifyEqual(string(lander.Visible),"off");
        end
    end
    methods (Static,Access=private)
        function sim=attachedOrbit()
            world=msp.defaultWorld(); world.AtmosphereHeight=0; world.SeaLevelDensity=0;
            sim=msp.Simulation(world,msp.LandingModule.install()); sim.loadScenario('orbit');
            saved=sim.exportState(); saved.State.fairingJettisoned=false; sim.importState(saved);
        end
    end
end
