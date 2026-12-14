classdef TestTransferPlanner < matlab.unittest.TestCase
    methods (TestClassSetup)
        function projectPath(testCase)
            root=fileparts(fileparts(fileparts(mfilename('fullpath'))));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(root));
        end
    end
    methods (Test)
        function hohmannMatchesEnergyAndHalfPeriod(testCase)
            mu=3.986004418e14; first=6678000; last=42164000;
            estimate=msp.TransferPlanner.hohmann(mu,first,last);
            testCase.verifyEqual(estimate.DepartureDV,2425.769030,'AbsTol',.01);
            testCase.verifyEqual(estimate.ArrivalDV,1466.838,'AbsTol',.02);
            a=(first+last)/2;
            energy1=(sqrt(mu/first)+estimate.DepartureDV)^2/2-mu/first;
            energy2=(sqrt(mu/last)-estimate.ArrivalDV)^2/2-mu/last;
            testCase.verifyEqual(energy1,-mu/(2*a),'RelTol',1e-13);
            testCase.verifyEqual(energy2,energy1,'RelTol',1e-13);
            testCase.verifyEqual(estimate.Time,pi*sqrt(a^3/mu),'RelTol',1e-14);
            inward=msp.TransferPlanner.hohmann(mu,last,first);
            testCase.verifyEqual(inward.DepartureDV,-estimate.ArrivalDV,'AbsTol',1e-10);
            testCase.verifyEqual(inward.ArrivalDV,-estimate.DepartureDV,'AbsTol',1e-10);
        end

        function universalLambertReachesBothEndpoints(testCase)
            mu=3.986004418e14; first=[5000;10000;2100]*1000; last=[-14600;2500;7000]*1000;
            normal=cross(first,last);
            for direction=[1 -1]
                [v1,v2]=msp.LambertSolver.solve(first,last,3600,mu,direction*normal);
                [arrived,velocity]=msp.ManeuverPlanner.propagate(first,v1,mu,3600);
                testCase.verifyEqual(arrived,last,'AbsTol',.05);
                testCase.verifyEqual(velocity,v2,'AbsTol',1e-5);
                testCase.verifyGreaterThan(dot(cross(first,v1),direction*normal),0);
            end
            [v1,~]=msp.LambertSolver.solve(first,last,3600,mu,normal);
            testCase.verifyEqual(v1,[-5992.495;1925.367;3245.638],'AbsTol',.02);
        end

        function lambertRotatesWithTheFullThreeDimensionalGeometry(testCase)
            mu=6.13125e11; first=[315000;0;0]; last=[-900000;700000;400000]; duration=3000;
            rotation=[cos(.4) -sin(.4) 0;sin(.4) cos(.4) 0;0 0 1]* ...
                [1 0 0;0 cos(.7) -sin(.7);0 sin(.7) cos(.7)];
            normal=[0;0;1];
            [v1,v2]=msp.LambertSolver.solve(first,last,duration,mu,normal);
            [rotated1,rotated2]=msp.LambertSolver.solve(rotation*first,rotation*last,duration,mu,rotation*normal);
            testCase.verifyEqual(rotated1,rotation*v1,'AbsTol',1e-8);
            testCase.verifyEqual(rotated2,rotation*v2,'AbsTol',1e-8);
        end

        function invalidOrCollinearLambertInputsAreExplicit(testCase)
            testCase.verifyError(@()msp.LambertSolver.solve([1;0;0],[-2;0;0],1,1,[0;0;1]), ...
                'msp:DegenerateTransfer');
            testCase.verifyError(@()msp.LambertSolver.solve([1;0;0],[0;2;0],0,1,[0;0;1]), ...
                'msp:InvalidTransfer');
            testCase.verifyError(@()msp.TransferPlanner.hohmann(1,-1,2),'msp:InvalidTransfer');
        end

        function unsuitableContextsReturnAnActionableResult(testCase)
            legacy=msp.Simulation(); legacy.loadScenario('orbit');
            result=msp.TransferPlanner.generate(legacy.snapshot(),'lith',20000);
            testCase.verifyFalse(result.Success); testCase.verifyNotEmpty(result.Status);
            model=testCase.defaultModel(); before=model.exportState();
            for target=["home","unknown"]
                result=msp.TransferPlanner.generate(model.snapshot(),target,20000);
                testCase.verifyFalse(result.Success); testCase.verifyEmpty(result.Plan);
            end
            result=msp.TransferPlanner.generate(model.snapshot(),'lith',100);
            testCase.verifyFalse(result.Success);
            result=msp.TransferPlanner.generate(model.snapshot(),'lith',1e8);
            testCase.verifyFalse(result.Success);
            testCase.verifyEqual(model.exportState(),before);
        end

        function inclinedDefaultMoonHasARealNumericalTransfer(testCase)
            model=testCase.defaultModel(); model.loadScenario('orbit');
            snapshot=model.snapshot(); before=model.exportState();
            result=msp.TransferPlanner.generate(snapshot,'lith',20000);
            testCase.assertTrue(result.Success,result.Status+" "+result.Search.LastFailure);
            testCase.verifyEqual(model.exportState(),before);
            testCase.verifyGreaterThanOrEqual(result.DepartureEpoch,snapshot.State.t);
            testCase.verifyLessThanOrEqual(result.DepartureEpoch-snapshot.State.t,msp.ManeuverPlanner.MaximumDelay);
            testCase.verifyGreaterThan(result.ArrivalEpoch,result.DepartureEpoch);
            testCase.verifyTrue(result.Encounter.HasEncounter);
            testCase.verifyTrue(result.Encounter.Closest.IsPeriapsis);
            testCase.verifyEqual(result.Encounter.Closest.Altitude,20000,'AbsTol',2000);
            testCase.verifyGreaterThan(result.Search.NumericalCandidates,0);
            testCase.verifyGreaterThan(abs(result.Plan.DeltaVelocity(3)),.1, ...
                'Inclined target transfer incorrectly remained in the initial equatorial plane.');
            testCase.verifyEqual(result.Plan.PredictionModel,"nbody");
            testCase.verifyLessThanOrEqual(max(abs(result.Components)),2000);
            testCase.verifyEqual(result.DepartureDV,norm(result.Plan.DeltaVelocity),'AbsTol',1e-10);
        end
    end
    methods (Static,Access=private)
        function model=defaultModel()
            model=msp.Simulation(msp.WorldDefinition.flightWorld(loadTestSystem()));
        end
    end
end
