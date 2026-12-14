classdef TestNBodyEphemeris < matlab.unittest.TestCase
    %TESTNBODYEPHEMERIS Independent invariants and deterministic table sampling.
    properties
        System
    end
    methods (TestMethodSetup)
        function prepare(testCase)
            root=fileparts(fileparts(fileparts(mfilename('fullpath'))));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(root));
            testCase.System=msp.WorldDefinition.load(fullfile(root,'worlds','test-system','world.json'));
            testCase.System.Dynamics=struct('Ephemeris',"nbody",'SpacecraftGravity',"nbody");
            testCase.System.Numerics.EphemerisStepSeconds=10;
            testCase.addTeardown(@()msp.NBodyEphemeris.clearCache());
            msp.NBodyEphemeris.clearCache();
        end
    end
    methods (Test)
        function twoMassesOrbitTheirBarycentreAndMatchAnalyticRelativeMotion(testCase)
            [system,r,v,mu]=testCase.binary();
            time=pi/2*sqrt(norm(r)^3/mu);
            expectedR=msp.ManeuverPlanner.propagate(r,v,mu,time);
            states=msp.CelestialEphemeris.stateAt(system,time);
            testCase.verifyEqual(states(2).Position-states(1).Position,expectedR,'AbsTol',.03);
            weights=[system.Bodies.Mu];
            testCase.verifyLessThan(norm([states.Position]*weights'/sum(weights)),1e-7);
            testCase.verifyGreaterThan(norm(states(1).Position-system.Bodies(1).InitialPosition),1e4);
            separation=states(2).Position-states(1).Position;
            testCase.verifyEqual(states(1).Acceleration,weights(2)*separation/norm(separation)^3,'AbsTol',1e-15);
            testCase.verifyLessThan(norm([states.Acceleration]*weights'/sum(weights)),1e-16);
        end

        function isolatedBinaryConservesEnergyMomentumAndAngularMomentum(testCase)
            [system,r,~,mu]=testCase.binary();
            period=2*pi*sqrt(norm(r)^3/mu);
            times=linspace(0,2*period,41);
            [positions,velocities]=msp.NBodyEphemeris.sampleTimes(system,times);
            weights=[system.Bodies.Mu]; energy=zeros(size(times));
            angular=zeros(3,numel(times)); momentum=zeros(3,numel(times));
            for k=1:numel(times)
                p=positions(:,:,k); v=velocities(:,:,k);
                energy(k)=sum(weights.*sum(v.^2,1))/2-weights(1)*weights(2)/norm(p(:,2)-p(:,1));
                angular(:,k)=sum(cross(p,v,1).*weights,2);
                momentum(:,k)=v*weights';
            end
            testCase.verifyLessThan(max(abs(energy-energy(1)))/abs(energy(1)),2e-8);
            testCase.verifyLessThan(max(vecnorm(angular-angular(:,1),2,1))/norm(angular(:,1)),2e-8);
            testCase.verifyLessThan(max(vecnorm(momentum,2,1))/sum(weights),1e-10);
        end

        function stepRefinementConvergesTowardTwoBodySolution(testCase)
            [system,r,v,mu]=testCase.binary(); time=2173.25;
            expected=msp.ManeuverPlanner.propagate(r,v,mu,time);
            coarse=system; coarse.Numerics.EphemerisStepSeconds=40;
            fine=system; fine.Numerics.EphemerisStepSeconds=20;
            first=msp.NBodyEphemeris.stateAt(coarse,time);
            second=msp.NBodyEphemeris.stateAt(fine,time);
            firstError=norm(first(:,2)-first(:,1)-expected);
            secondError=norm(second(:,2)-second(:,1)-expected);
            testCase.verifyGreaterThan(firstError,5*secondError);
            testCase.verifyLessThan(secondError,.5);
        end

        function thirdMassPerturbsBothParentAndMoon(testCase)
            [binary,~,~,~]=testCase.binary(); system=binary;
            body=system.Bodies(2); body.Id="perturber"; body.ParentId="";
            body.Mu=2e11; body.Radius=30000;
            body.InitialPosition=[0;1.8e6;1.2e6]; body.InitialVelocity=[-100;0;0];
            system.Bodies(3)=body; system=msp.WorldDefinition.validate(system);
            original=msp.NBodyEphemeris.stateAt(binary,600);
            perturbed=msp.NBodyEphemeris.stateAt(system,600);
            testCase.verifyGreaterThan(norm(perturbed(:,1)-original(:,1)),1000);
            testCase.verifyGreaterThan(norm((perturbed(:,2)-perturbed(:,1))-(original(:,2)-original(:,1))),100);
            states=msp.CelestialEphemeris.stateAt(system,600);
            testCase.verifyNumElements(states,3);
            testCase.verifyEqual([states.Position],perturbed);
        end

        function arbitraryOriginAndUniformBoostDoNotChangeRelativeMotion(testCase)
            [system,~,~,~]=testCase.binary(); shifted=system;
            offset=[1e9;-4e8;7e8]; boost=[1200;-300;700]; time=713.25;
            for k=1:2
                shifted.Bodies(k).InitialPosition=shifted.Bodies(k).InitialPosition+offset;
                shifted.Bodies(k).InitialVelocity=shifted.Bodies(k).InitialVelocity+boost;
            end
            [r,v,a]=msp.NBodyEphemeris.stateAt(system,time);
            [r2,v2,a2]=msp.NBodyEphemeris.stateAt(shifted,time);
            testCase.verifyEqual(r2,r+offset+time*boost,'AbsTol',5e-5);
            testCase.verifyEqual(v2,v+boost,'AbsTol',1e-7);
            testCase.verifyEqual(a2,a,'AbsTol',1e-10);
        end

        function interpolationDoesNotCreateVelocityFromHugeGlobalOrigin(testCase)
            system=testCase.System; system.Bodies=system.Bodies(1);
            origin=[1e15;-4e14;7e14]; velocity=[12345;-7890;2345];
            system.Bodies(1).InitialPosition=origin;
            system.Bodies(1).InitialVelocity=velocity;
            system=msp.WorldDefinition.validate(system);
            for time=[.01 .123 2.125 7.777]
                [r,v,a]=msp.NBodyEphemeris.stateAt(system,time);
                testCase.verifyEqual(r,origin+time*velocity);
                testCase.verifyEqual(v,velocity,'AbsTol',1e-10);
                testCase.verifyEqual(a,zeros(3,1));
            end
        end

        function impossibleCacheHorizonFailsBeforeAllocatingTrajectory(testCase)
            system=testCase.System;
            initial=msp.NBodyEphemeris.precompute(system,0);
            testCase.verifyError(@()msp.NBodyEphemeris.precompute(system,1e12),'msp:EphemerisHorizon');
            after=msp.NBodyEphemeris.precompute(system,0);
            testCase.verifyEqual(after.CacheBytes,initial.CacheBytes);
            testCase.verifyLessThanOrEqual(after.CacheBytes,after.CacheLimitBytes);
            testCase.verifyEqual(after.GridSamples,1);
        end

        function queriesPrecomputeAndCacheResetGiveIdenticalStates(testCase)
            [system,~,~,~]=testCase.binary(); before=system;
            times=[813.123,-173.7,0,1200,19.5];
            [r,v]=msp.NBodyEphemeris.sampleTimes(system,times);
            msp.NBodyEphemeris.clearCache(); report=msp.NBodyEphemeris.precompute(system,5000);
            for k=numel(times):-1:1
                [nextR,nextV]=msp.NBodyEphemeris.stateAt(system,times(k));
                testCase.verifyEqual(nextR,r(:,:,k)); testCase.verifyEqual(nextV,v(:,:,k));
            end
            testCase.verifyEqual(report.ThroughSeconds,5000);
            testCase.verifyEqual(system,before);
            restored=msp.WorldDefinition.validate(jsondecode(jsonencode(system)));
            [nextR,nextV]=msp.NBodyEphemeris.stateAt(restored,times(1));
            testCase.verifyEqual(nextR,r(:,:,1)); testCase.verifyEqual(nextV,v(:,:,1));
        end

        function bodyOrderingAndSourceFileNamesDoNotDefineTheDynamics(testCase)
            system=testCase.System; time=431.125;
            original=msp.CelestialEphemeris.stateAt(system,time);
            reordered=system; reordered.Bodies=reordered.Bodies([3 1 2]);
            reordered.SourceFile="different-source.json";
            other=msp.CelestialEphemeris.stateAt(reordered,time);
            for k=1:numel(original)
                idx=find(string({other.Id})==original(k).Id,1);
                testCase.verifyEqual(other(idx).Position,original(k).Position,'AbsTol',1e-7);
                testCase.verifyEqual(other(idx).Velocity,original(k).Velocity,'AbsTol',1e-10);
            end
            changed=system; changed.Bodies(2).Mu=2*changed.Bodies(2).Mu;
            changedStates=msp.CelestialEphemeris.stateAt(changed,0);
            initial=msp.CelestialEphemeris.stateAt(system,0);
            testCase.verifyGreaterThan(norm(changedStates(1).Acceleration-initial(1).Acceleration),1e-5);
        end

        function closeFlybyInterpolationUsesAcceptedSubsteps(testCase)
            [system,~,~,~]=testCase.binary();
            system.Bodies(1).InitialPosition=zeros(3,1); system.Bodies(1).InitialVelocity=zeros(3,1);
            system.Bodies(2).InitialPosition=[-1e6;4e5;0]; system.Bodies(2).InitialVelocity=[5000;0;0];
            coarse=system; coarse.Numerics.EphemerisStepSeconds=600;
            fine=system; fine.Numerics.EphemerisStepSeconds=.1;
            before=msp.NBodyEphemeris.precompute(coarse,0);
            r=msp.NBodyEphemeris.stateAt(coarse,201.25);
            after=msp.NBodyEphemeris.precompute(coarse,0);
            testCase.verifyGreaterThan(after.CacheBytes,before.CacheBytes);
            testCase.verifyLessThanOrEqual(after.CacheBytes,after.CacheLimitBytes);
            reference=msp.NBodyEphemeris.stateAt(fine,201.25);
            testCase.verifyLessThan(norm((r(:,2)-r(:,1))-(reference(:,2)-reference(:,1))),2);
        end

        function collisionsAndInvalidNumericsFailExplicitly(testCase)
            [system,~,~,~]=testCase.binary();
            system.Bodies(1).InitialPosition=zeros(3,1); system.Bodies(1).InitialVelocity=zeros(3,1);
            system.Bodies(2).InitialPosition=[3e5;0;0]; system.Bodies(2).InitialVelocity=[-500;0;0];
            system=msp.WorldDefinition.validate(system); % A radial N-body initial state is valid.
            testCase.verifyError(@()msp.NBodyEphemeris.stateAt(system,100),'msp:CelestialCollision');
            invalid=testCase.System; invalid.Numerics.EphemerisStepSeconds=0;
            testCase.verifyError(@()msp.WorldDefinition.validate(invalid),'msp:InvalidWorldDefinition');
            invalid=testCase.System; invalid.Numerics.PrecomputeSeconds=Inf;
            testCase.verifyError(@()msp.WorldDefinition.validate(invalid),'msp:InvalidWorldDefinition');
            testCase.verifyError(@()msp.NBodyEphemeris.stateAt(testCase.System,NaN),'msp:InvalidEphemerisInput');
            testCase.verifyError(@()msp.NBodyEphemeris.precompute(testCase.System,-1),'msp:InvalidEphemerisInput');
        end
    end

    methods (Access=private)
        function [system,r,v,mu]=binary(testCase)
            system=testCase.System; system.Bodies=system.Bodies(1:2);
            system.Bodies(1).Mu=5e11; system.Bodies(2).Mu=1e10;
            mu=sum([system.Bodies.Mu]); r=[1e6;0;0];
            v=sqrt(mu/norm(r))*[0;cosd(27);sind(27)];
            weight=system.Bodies(2).Mu/mu;
            system.Bodies(1).InitialPosition=-weight*r;
            system.Bodies(1).InitialVelocity=-weight*v;
            system.Bodies(2).InitialPosition=(1-weight)*r;
            system.Bodies(2).InitialVelocity=(1-weight)*v;
            system=msp.WorldDefinition.validate(system);
        end
    end
end
