classdef TestOrbitCurve < matlab.unittest.TestCase
    methods (TestClassSetup)
        function projectPath(testCase)
            root=fileparts(fileparts(fileparts(mfilename('fullpath'))));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(root));
        end
    end
    methods (Test)
        function eccentricOrbitConcentratesSamplesNearPeriapsis(testCase)
            mu=6.13125e11; axis=1.5e6; eccentricity=.8;
            radius=axis*(1-eccentricity); period=2*pi*sqrt(axis^3/mu);
            r0=[radius;0;0]; v0=[0;sqrt(mu*(2/radius-1/axis));0];
            evaluate=@(t)TestOrbitCurve.kepler(t,r0,v0,mu);
            curve=msp.OrbitCurve.sample(evaluate,linspace(0,1.1*period,33),struct('Mu',mu));
            testCase.verifyTrue(curve.IsPeriodic);
            testCase.verifyEqual(curve.Period,period,'AbsTol',.002);
            testCase.verifyEqual(curve.Positions(:,end),curve.Positions(:,1),'AbsTol',3);
            testCase.verifyTrue(all(diff(curve.Times)>0));
            testCase.verifyLessThanOrEqual(numel(curve.Times),2001);
            testCase.verifyFalse(curve.SamplingLimited);
            middle=(curve.Times(1:end-1)+curve.Times(2:end))/2;
            radii=zeros(size(middle)); errors=zeros(size(middle));
            for k=1:numel(middle)
                state=evaluate(middle(k)); radii(k)=norm(state(1:3));
                chord=curve.Positions(:,k+1)-curve.Positions(:,k);
                fraction=max(0,min(1,dot(state(1:3)-curve.Positions(:,k),chord)/dot(chord,chord)));
                errors(k)=norm(state(1:3)-curve.Positions(:,k)-fraction*chord)/radii(k);
            end
            steps=diff(curve.Times);
            testCase.verifyLessThan(median(steps(radii<1.5*radius)), ...
                median(steps(radii>.8*axis*(1+eccentricity)))/8);
            testCase.verifyLessThan(max(errors),3.1e-4);
        end

        function closureUsesMovingReferencePositionAndVelocity(testCase)
            mu=6.13125e11; radius=350000; period=2*pi*sqrt(radius^3/mu);
            origin=@(t)[2e6+70*t;-3e6+20*t;8e5-30*t;70;20;-30];
            evaluate=@(t)TestOrbitCurve.circle(t,radius,mu)+origin(t);
            curve=msp.OrbitCurve.sample(evaluate,linspace(100,100+2.3*period,41), ...
                struct('Reference',origin,'Mu',mu));
            testCase.verifyTrue(curve.IsPeriodic);
            testCase.verifyEqual(curve.Period,period,'AbsTol',.002);
            first=[curve.Positions(:,1);curve.Velocities(:,1)]-origin(curve.Times(1));
            last=[curve.Positions(:,end);curve.Velocities(:,end)]-origin(curve.Times(end));
            testCase.verifyEqual(last,first,'AbsTol',3);
            testCase.verifyGreaterThan(norm(curve.Positions(:,end)-curve.Positions(:,1)),10000);
            testCase.verifyEqual([curve.Positions(:,end);curve.Velocities(:,end)], ...
                evaluate(curve.Times(end)),'AbsTol',1e-10);
        end

        function openAndNonrecurrentPathsKeepTheirWholeHorizon(testCase)
            mu=6.13125e11; radius=350000; period=2*pi*sqrt(radius^3/mu);
            hyperbola=@(t)TestOrbitCurve.kepler(t,[radius;0;0],[0;2400;0],mu);
            open=msp.OrbitCurve.sample(hyperbola,linspace(0,10000,33),struct('Mu',mu));
            testCase.verifyFalse(open.IsPeriodic);
            testCase.verifyEqual(open.Times(end),10000);
            near=msp.OrbitCurve.sample(@(t)TestOrbitCurve.circle(t,radius,mu), ...
                [0 period*.001],struct('Mu',mu));
            testCase.verifyFalse(near.IsPeriodic);
            testCase.verifyEqual(near.DisplayEndTime,period*.001);
            drifting=msp.OrbitCurve.sample(@(t)TestOrbitCurve.expanding(t,radius,mu), ...
                linspace(0,2.2*period,33),struct('Mu',mu));
            testCase.verifyFalse(drifting.IsPeriodic);
            testCase.verifyEqual(drifting.Times(end),2.2*period);
        end

        function coastCanPreserveMultipleRevolutionsAndZeroDuration(testCase)
            mu=6.13125e11; radius=350000; period=2*pi*sqrt(radius^3/mu);
            evaluate=@(t)TestOrbitCurve.circle(t,radius,mu);
            curve=msp.OrbitCurve.sample(evaluate,linspace(0,3.2*period,33), ...
                struct('Mu',mu,'DetectPeriod',false));
            testCase.verifyFalse(curve.IsPeriodic);
            testCase.verifyEqual(curve.Times(end),3.2*period);
            testCase.verifyLessThanOrEqual(numel(curve.Times),2001);
            zero=msp.OrbitCurve.sample(evaluate,zeros(1,33),struct('Mu',mu));
            testCase.verifyEqual(zero.Times,0);
            testCase.verifyEqual(zero.Positions,[radius;0;0]);
            testCase.verifyFalse(zero.IsPeriodic);
        end

        function quarticTraceSamplesAndEndpointsAreExact(testCase)
            coefficients=reshape(1:30,6,5);
            initial=coefficients(:,1); terminal=sum(coefficients,2);
            trace=struct('Times',[10 30],'Positions',[initial(1:3) terminal(1:3)], ...
                'Velocities',[initial(4:6) terminal(4:6)],'EndTime',30, ...
                'EndPosition',terminal(1:3),'EndVelocity',terminal(4:6), ...
                'Segments',struct('Time',10,'Step',20,'Fraction',1,'Coefficients',coefficients));
            times=[10 12.5 19 29.9 30]; u=(times-10)/20;
            actual=msp.OrbitCurve.sampleTrace(trace,times);
            expected=coefficients*[ones(size(u));u;u.^2;u.^3;u.^4];
            testCase.verifyEqual(actual,expected,'AbsTol',1e-12);
            testCase.verifyEqual(actual(:,1),initial);
            testCase.verifyEqual(actual(:,end),terminal);
            testCase.verifyError(@()msp.OrbitCurve.sampleTrace(trace,31),'msp:InvalidOrbitCurve');
        end

        function numericalDisplayClosurePreservesIntegratedMetadata(testCase)
            world=msp.defaultWorld(); radius=world.Radius+65000;
            r0=[radius;0;0]; v0=[0;sqrt(world.Mu/radius);0];
            period=2*pi*sqrt(radius^3/world.Mu);
            trace=msp.TrajectoryPredictor.propagate(world,0,r0,v0,1.12*period, ...
                struct('Samples',3,'DenseOutput',true,'RelTol',1e-11,'AbsTol',1e-7));
            before=trace;
            curve=msp.OrbitCurve.fromTrace(world,trace,"home");
            testCase.verifyEqual(trace,before);
            testCase.verifyTrue(curve.IsPeriodic);
            testCase.verifyEqual(curve.Period,period,'AbsTol',.002);
            testCase.verifyEqual(curve.EndTime,trace.EndTime);
            testCase.verifyEqual(curve.EndPosition,trace.EndPosition);
            testCase.verifyEqual(curve.Segments,trace.Segments);
            testCase.verifyEqual(curve.Event,trace.Event);
            testCase.verifyEqual(curve.DisplayEndTime,curve.Times(end));
            testCase.verifyLessThan(curve.DisplayEndTime,curve.EndTime);
            values=msp.OrbitCurve.sampleTrace(trace,curve.Times);
            % Scalar and vector Horner calls may differ by a few ulps at
            % planetary coordinate scales; 10 nm remains far below solver accuracy.
            testCase.verifyEqual(curve.Positions,values(1:3,:),'AbsTol',1e-8);
            testCase.verifyEqual(curve.Velocities,values(4:6,:),'AbsTol',1e-10);
            for k=1:numel(curve.Times)
                expected=TestOrbitCurve.kepler(curve.Times(k),r0,v0,world.Mu);
                testCase.verifyEqual(values(1:3,k),expected(1:3),'AbsTol',.02);
            end
        end

        function sampleBudgetAndInvalidInputAreExplicit(testCase)
            mu=6.13125e11; radius=350000; period=2*pi*sqrt(radius^3/mu);
            evaluate=@(t)TestOrbitCurve.circle(t,radius,mu);
            curve=msp.OrbitCurve.sample(evaluate,[0 period], ...
                struct('DetectPeriod',false,'MaxSamples',17,'RelativeChordTolerance',1e-8));
            testCase.verifyEqual(numel(curve.Times),17);
            testCase.verifyTrue(curve.SamplingLimited);
            testCase.verifyTrue(all(diff(curve.Times)>0));
            testCase.verifyError(@()msp.OrbitCurve.sample(evaluate,[2 1]),'msp:InvalidOrbitCurve');
            testCase.verifyError(@()msp.OrbitCurve.sample(evaluate,[0 1],struct('MaxSamples',2002)), ...
                'msp:InvalidOrbitCurve');
        end
    end
    methods (Static,Access=private)
        function state=kepler(time,r0,v0,mu)
            [position,velocity]=msp.ManeuverPlanner.propagate(r0,v0,mu,time);
            state=[position;velocity];
        end
        function state=circle(time,radius,mu)
            rate=sqrt(mu/radius^3); angle=rate*time;
            state=[radius*cos(angle);radius*sin(angle);0;-radius*rate*sin(angle);radius*rate*cos(angle);0];
        end
        function state=expanding(time,radius,mu)
            rate=sqrt(mu/radius^3); period=2*pi/rate;
            growth=.06*radius/period; distance=radius+growth*time; angle=rate*time;
            state=[distance*cos(angle);distance*sin(angle);0; ...
                growth*cos(angle)-distance*rate*sin(angle);growth*sin(angle)+distance*rate*cos(angle);0];
        end
    end
end
