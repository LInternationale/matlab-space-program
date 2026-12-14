classdef TestManeuverPlanner < matlab.unittest.TestCase
    %TESTMANEUVERPLANNER Analytic references and read-only planning limits.
    methods (TestClassSetup)
        function addProjectPath(testCase)
            root=fileparts(fileparts(fileparts(mfilename('fullpath'))));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(root));
        end
    end

    methods (Test)
        function circularQuarterOrbitMatchesAnalyticSolution(testCase)
            sim=msp.Simulation(); sim.loadScenario('orbit');
            s=sim.State; mu=sim.World.Mu;
            rate=sqrt(mu/norm(s.r)^3); duration=pi/(2*rate);
            [r,v]=msp.ManeuverPlanner.propagate(s.r,s.v,mu,duration);
            testCase.verifyEqual(r,s.v/rate,'AbsTol',1e-5);
            testCase.verifyEqual(v,-rate*s.r,'AbsTol',1e-8);
            plan=msp.ManeuverPlanner.create(sim.snapshot(),duration,[0;0;0]);
            testCase.verifyEqual(plan.Position,r,'AbsTol',1e-6);
            testCase.verifyEqual(plan.Epoch,s.t+duration,'AbsTol',1e-10);
        end

        function ellipticPropagationConservesEnergyAndClosesOrbit(testCase)
            mu=3.986004418e14; r0=[8e6;0;0]; v0=[400;6800;1200];
            originalEnergy=dot(v0,v0)/2-mu/norm(r0);
            originalH=cross(r0,v0); a=-mu/(2*originalEnergy);
            period=2*pi*sqrt(a^3/mu);
            [r,v]=msp.ManeuverPlanner.propagate(r0,v0,mu,.67*period);
            testCase.verifyEqual(dot(v,v)/2-mu/norm(r),originalEnergy,'RelTol',1e-11);
            testCase.verifyEqual(cross(r,v),originalH,'RelTol',1e-11,'AbsTol',1e-3);
            [closedR,closedV]=msp.ManeuverPlanner.propagate(r0,v0,mu,3*period);
            testCase.verifyEqual(closedR,r0,'AbsTol',1e-5);
            testCase.verifyEqual(closedV,v0,'AbsTol',1e-8);
        end

        function hyperbolicPropagationConservesEnergyAndIsReversible(testCase)
            mu=3.986004418e14; r0=[8e6;0;0]; v0=[-2000;12000;1000];
            [r,v]=msp.ManeuverPlanner.propagate(r0,v0,mu,3600);
            energy0=dot(v0,v0)/2-mu/norm(r0);
            testCase.verifyGreaterThan(energy0,0);
            testCase.verifyEqual(dot(v,v)/2-mu/norm(r),energy0,'RelTol',1e-10);
            [backR,backV]=msp.ManeuverPlanner.propagate(r,v,mu,-3600);
            testCase.verifyEqual(backR,r0,'AbsTol',1e-4);
            testCase.verifyEqual(backV,v0,'AbsTol',1e-7);
        end

        function parabolicPropagationUsesFiniteContinuousLimit(testCase)
            mu=3.986004418e14; r0=[8e6;0;0]; v0=[0;sqrt(2*mu/norm(r0));0];
            [r,v]=msp.ManeuverPlanner.propagate(r0,v0,mu,2000);
            testCase.verifyTrue(all(isfinite([r;v])));
            testCase.verifyEqual(dot(v,v)/2-mu/norm(r),0,'AbsTol',1e-5);
            testCase.verifyEqual(cross(r,v),cross(r0,v0),'RelTol',1e-10,'AbsTol',1e-3);
            [nearR,~]=msp.ManeuverPlanner.propagate(r0,v0*(1+1e-9),mu,2000);
            testCase.verifyLessThan(norm(nearR-r),.2);
        end

        function tangentialBurnRaisesOrLowersOppositeApsis(testCase)
            sim=msp.Simulation(); sim.loadScenario('orbit');
            snapshot=sim.snapshot(); altitude=norm(sim.State.r)-sim.World.Radius;
            raised=msp.ManeuverPlanner.create(snapshot,0,[100;0;0]);
            lowered=msp.ManeuverPlanner.create(snapshot,0,[-100;0;0]);
            testCase.verifyEqual(raised.After.Periapsis,altitude,'AbsTol',1e-5);
            testCase.verifyGreaterThan(raised.After.Apoapsis,altitude+1000);
            testCase.verifyEqual(lowered.After.Apoapsis,altitude,'AbsTol',1e-5);
            testCase.verifyLessThan(lowered.After.Periapsis,altitude-1000);
        end

        function normalBurnChangesInclinationByAnalyticAngle(testCase)
            sim=msp.Simulation(); sim.loadScenario('orbit');
            normalDelta=200;
            plan=msp.ManeuverPlanner.create(sim.snapshot(),0,[0;0;normalDelta]);
            testCase.verifyEqual(plan.After.InclinationDeg, ...
                atan2d(normalDelta,norm(sim.State.v)),'AbsTol',1e-9);
            testCase.verifyEqual(plan.DeltaVelocity,[0;0;normalDelta],'AbsTol',1e-9);
        end

        function planRotatesWithItsInertialFrame(testCase)
            sim=msp.Simulation(); sim.loadScenario('orbit');
            snapshot=sim.snapshot(); components=[90;25;-50];
            reference=msp.ManeuverPlanner.create(snapshot,120,components);
            a=.71; rotation=[cos(a) 0 sin(a);0 1 0;-sin(a) 0 cos(a)];
            snapshot.State.r=rotation*snapshot.State.r;
            snapshot.State.v=rotation*snapshot.State.v;
            rotated=msp.ManeuverPlanner.create(snapshot,120,components);
            testCase.verifyEqual(rotated.Position,rotation*reference.Position,'AbsTol',1e-6);
            testCase.verifyEqual(rotated.DeltaVelocity,rotation*reference.DeltaVelocity,'AbsTol',1e-8);
            testCase.verifyEqual(rotated.Basis'*rotated.Basis,eye(3),'AbsTol',1e-12);
            testCase.verifyEqual(rotated.Basis(:,2),rotated.Position/norm(rotated.Position),'AbsTol',1e-12);
        end

        function eccentricNodeUsesTheSameVelocityFrameAsNavigation(testCase)
            sim=msp.Simulation(); sim.loadScenario('orbit');
            snapshot=sim.snapshot(); snapshot.State.v=snapshot.State.v+[100;80;0];
            plan=msp.ManeuverPlanner.create(snapshot,0,[60;30;20]);
            [basis,valid]=msp.NavigationFrame.basis(plan.Position,plan.PreVelocity);
            testCase.verifyTrue(all(valid));
            testCase.verifyEqual(plan.Basis,basis,'AbsTol',1e-12);
            testCase.verifyEqual(plan.Basis(:,1),plan.PreVelocity/norm(plan.PreVelocity),'AbsTol',1e-12);
            testCase.verifyEqual(dot(plan.Basis(:,2),plan.PreVelocity),0,'AbsTol',1e-10);
            testCase.verifyGreaterThan(dot(plan.Basis(:,2),plan.Position),0);
            testCase.verifyEqual(plan.DeltaVelocity,basis*[60;30;20],'AbsTol',1e-10);
        end

        function coastCannotSkipAnAtmosphericPassBetweenEndpoints(testCase)
            sim=msp.Simulation(); sim.loadScenario('orbit');
            snapshot=sim.snapshot(); mu=snapshot.World.Mu;
            apo=snapshot.World.Radius+120000; peri=snapshot.World.Radius+20000;
            a=(apo+peri)/2; period=2*pi*sqrt(a^3/mu);
            snapshot.State.r=[apo;0;0];
            snapshot.State.v=[0;sqrt(mu*(2/apo-1/a));0];
            [endR,~]=msp.ManeuverPlanner.propagate(snapshot.State.r,snapshot.State.v,mu,period);
            testCase.verifyGreaterThan(norm(endR),snapshot.World.Radius+snapshot.World.AtmosphereHeight);
            testCase.verifyError(@()msp.ManeuverPlanner.create(snapshot,period,[0;0;0]), ...
                'msp:PlanUnavailable');
        end

        function deorbitPreviewStopsAtFirstSurfaceContact(testCase)
            sim=msp.Simulation(); sim.loadScenario('orbit');
            plan=msp.ManeuverPlanner.create(sim.snapshot(),0,[-400;0;0]);
            testCase.verifyTrue(plan.IntersectsAtmosphere);
            testCase.verifyTrue(plan.ImpactsSurface);
            radii=vecnorm(plan.PlannedPath,2,1);
            testCase.verifyGreaterThanOrEqual(min(radii),sim.World.Radius-1e-6);
            testCase.verifyEqual(radii(end),sim.World.Radius,'AbsTol',1e-4);
            testCase.verifyEqual(plan.PlannedPath(:,1),plan.Position,'AbsTol',1e-8);
        end

        function escapePreviewIsFiniteOpenAndRangeLimited(testCase)
            sim=msp.Simulation(); sim.loadScenario('orbit');
            plan=msp.ManeuverPlanner.create(sim.snapshot(),0,[1000;0;0]);
            testCase.verifyEqual(plan.After.Apoapsis,Inf);
            testCase.verifyTrue(plan.PreviewTruncated);
            testCase.verifyTrue(all(isfinite(plan.PlannedPath(:))));
            testCase.verifyLessThanOrEqual(max(vecnorm(plan.PlannedPath,2,1)),12*sim.World.Radius+1e-5);
            testCase.verifyGreaterThan(norm(plan.PlannedPath(:,end)-plan.PlannedPath(:,1)),sim.World.Radius);
            testCase.verifyFalse(plan.ImpactsSurface);
        end

        function creationIsReadOnlyAndBurnEstimateMatchesRocketEquation(testCase)
            sim=msp.Simulation(); sim.loadScenario('orbit');
            before=sim.exportState(); snapshot=sim.snapshot();
            plan=msp.ManeuverPlanner.create(snapshot,90,[80;20;0]);
            after=sim.exportState();
            testCase.verifyEqual(after,before);
            exhaust=sim.Craft.Isp2*9.80665;
            mass=snapshot.Telemetry.mass;
            expectedFuel=mass*(1-exp(-norm([80;20;0])/exhaust));
            testCase.verifyEqual(plan.FuelRequired,expectedFuel,'AbsTol',1e-9);
            testCase.verifyEqual(plan.BurnSecondsEstimate,expectedFuel*exhaust/sim.Craft.Thrust2,'AbsTol',1e-10);
            testCase.verifyTrue(plan.EngineAvailable);
            testCase.verifyTrue(plan.EnoughFuel);
        end

        function capsuleMayPreviewButCannotPretendToHaveAnEngine(testCase)
            sim=msp.Simulation(); sim.loadScenario('orbit'); sim.separateStage();
            plan=msp.ManeuverPlanner.create(sim.snapshot(),0,[30;0;0]);
            testCase.verifyFalse(plan.EngineAvailable);
            testCase.verifyFalse(plan.EnoughFuel);
            testCase.verifyEqual(plan.BurnSecondsEstimate,Inf);
            testCase.verifyEqual(plan.AvailableDeltaV,0);
        end

        function insufficientCurrentStageFuelIsReported(testCase)
            sim=msp.Simulation(); sim.loadScenario('orbit');
            snapshot=sim.snapshot(); snapshot.State.fuel(2)=.1;
            plan=msp.ManeuverPlanner.create(snapshot,0,[500;0;0]);
            testCase.verifyTrue(plan.EngineAvailable);
            testCase.verifyFalse(plan.EnoughFuel);
            testCase.verifyGreaterThan(plan.FuelRequired,plan.FuelAvailable);
        end

        function invalidAndUnavailablePlansFailClearly(testCase)
            sim=msp.Simulation();
            testCase.verifyError(@()msp.ManeuverPlanner.create(sim.snapshot(),0,[0;0;0]),'msp:PlanUnavailable');
            sim.loadScenario('return');
            testCase.verifyError(@()msp.ManeuverPlanner.create(sim.snapshot(),0,[0;0;0]),'msp:PlanUnavailable');
            sim.loadScenario('orbit'); snapshot=sim.snapshot();
            testCase.verifyError(@()msp.ManeuverPlanner.create(snapshot,-1,[0;0;0]),'msp:InvalidManeuver');
            testCase.verifyError(@()msp.ManeuverPlanner.create(snapshot,msp.ManeuverPlanner.MaximumDelay+1,[0;0;0]),'msp:InvalidManeuver');
            testCase.verifyError(@()msp.ManeuverPlanner.create(snapshot,10,[2001;0;0]),'msp:InvalidManeuver');
            testCase.verifyError(@()msp.ManeuverPlanner.create(snapshot,10,[NaN;0;0]),'msp:InvalidManeuver');
            snapshot.State.v=snapshot.State.r/norm(snapshot.State.r)*100;
            testCase.verifyError(@()msp.ManeuverPlanner.create(snapshot,0,[0;0;0]),'msp:PlanUnavailable');
        end
    end
end
