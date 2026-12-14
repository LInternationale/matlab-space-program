classdef NBodyEphemeris < handle
    %NBODYEPHEMERIS Cached Newtonian point-mass celestial trajectories.
    % Fixed epoch-anchored grid nodes are integrated with RK4. Queries inside
    % a cell use cubic Hermite interpolation; their order cannot change the
    % trajectory. Every body gravitates, regardless of its ParentId.
    properties (Access=private)
        Mu
        Radii
        GridStep
        Initial
        Positive
        Negative
        PositiveDense = {}
        NegativeDense = {}
        PositiveCount = 1
        NegativeCount = 1
        NodeLimit
        CacheBytes = 0
        CacheLimitBytes = 64*1024^2
        SampleTime = NaN
        SamplePosition
        SampleVelocity
        SampleAcceleration
    end

    methods (Static)
        function [position,velocity,acceleration]=stateAt(system,time)
            msp.NBodyEphemeris.validTimes(time,true);
            engine=msp.NBodyEphemeris.engine(system);
            % The force, atmosphere, contact and navigation queries share
            % exact RK stage epochs. Keep a single sample per physical system.
            if time~=engine.SampleTime
                [engine.SamplePosition,engine.SampleVelocity]=engine.sample(double(time));
                engine.SampleTime=double(time); engine.SampleAcceleration=[];
            end
            position=engine.SamplePosition; velocity=engine.SampleVelocity;
            if nargout>2
                if isempty(engine.SampleAcceleration), engine.SampleAcceleration=engine.gravity(position); end
                acceleration=engine.SampleAcceleration;
            end
        end

        function [positions,velocities]=sampleTimes(system,times)
            % Arrays are 3-by-body-count-by-sample-count, in supplied order.
            msp.NBodyEphemeris.validTimes(times,false);
            engine=msp.NBodyEphemeris.engine(system);
            positions=zeros(3,numel(engine.Mu),numel(times));
            velocities=zeros(size(positions));
            for k=1:numel(times)
                [positions(:,:,k),velocities(:,:,k)]=engine.sample(double(times(k)));
            end
        end

        function clearCache()
            msp.NBodyEphemeris.engine([]);
        end

        function report=precompute(system,endTime)
            % Worlds may prepare a celestial table once during loading.
            if nargin<2, endTime=system.Numerics.PrecomputeSeconds; end
            msp.NBodyEphemeris.validTimes(endTime,true);
            if endTime<0, error('msp:InvalidEphemerisInput','Precompute duration must be nonnegative.'); end
            engine=msp.NBodyEphemeris.engine(system);
            engine.sample(double(endTime));
            report=struct('ThroughSeconds',endTime,'GridStepSeconds',engine.GridStep, ...
                'GridSamples',engine.PositiveCount,'BodyCount',numel(engine.Mu), ...
                'CacheBytes',engine.CacheBytes,'CacheLimitBytes',engine.CacheLimitBytes);
        end
    end

    methods (Static,Access=private)
        function result=engine(system)
            % Only translational inputs identify this numerical trajectory;
            % source filenames, labels and renderer metadata cannot alias it.
            persistent keys engines
            result=[];
            if isempty(system), keys={}; engines={}; return; end
            step=10;
            if isfield(system,'Numerics') && isfield(system.Numerics,'EphemerisStepSeconds')
                step=system.Numerics.EphemerisStepSeconds;
            end
            if ~isnumeric(step) || ~isscalar(step) || ~isfinite(step) || step<=0
                error('msp:InvalidEphemerisInput','EphemerisStepSeconds must be positive.');
            end
            bodies=system.Bodies;
            key=[step;numel(bodies);[bodies.Mu]';[bodies.Radius]'; ...
                reshape([bodies.InitialPosition],[],1);reshape([bodies.InitialVelocity],[],1)];
            for k=1:numel(keys)
                if isequal(keys{k},key)
                    result=engines{k};
                    % Most recently used entry first; at most three systems.
                    if k>1
                        keys=[keys(k) keys(1:k-1) keys(k+1:end)];
                        engines=[engines(k) engines(1:k-1) engines(k+1:end)];
                    end
                    return;
                end
            end
            result=msp.NBodyEphemeris(system,step);
            keys=[{key} keys]; engines=[{result} engines];
            keys=keys(1:min(3,numel(keys))); engines=engines(1:min(3,numel(engines)));
        end

        function validTimes(times,scalarRequired)
            if ~isnumeric(times) || ~isreal(times) || isempty(times) || ...
                    ~isvector(times) || any(~isfinite(times(:))) || (scalarRequired && ~isscalar(times))
                error('msp:InvalidEphemerisInput','Time must contain finite real TDB seconds from the epoch.');
            end
        end
    end

    methods (Access=private)
        function obj=NBodyEphemeris(system,step)
            obj.Mu=[system.Bodies.Mu]; obj.Radii=[system.Bodies.Radius];
            obj.GridStep=step;
            obj.Initial=[[system.Bodies.InitialPosition];[system.Bodies.InitialVelocity]];
            obj.gravity(obj.Initial(1:3,:)); % Reject coincident/overlapping inputs.
            width=numel(obj.Initial);
            % Positive/negative grids AND close-encounter dense data share
            % one 64 MiB payload budget. MATLAB object overhead is additional.
            obj.NodeLimit=max(1024,floor(obj.CacheLimitBytes/(8*width)));
            obj.Positive=zeros(width,1024); obj.Negative=zeros(width,1024);
            obj.CacheBytes=2*width*1024*8;
            obj.Positive(:,1)=obj.Initial(:); obj.Negative(:,1)=obj.Initial(:);
        end

        function [position,velocity]=sample(obj,time)
            if time==0
                position=obj.Initial(1:3,:); velocity=obj.Initial(4:6,:); return;
            end
            scaled=abs(time)/obj.GridStep; index=floor(scaled); fraction=scaled-index;
            direction=sign(time);
            needed=index+1+(fraction>0);
            if needed>obj.NodeLimit
                error('msp:EphemerisHorizon','Requested time exceeds the cached ephemeris horizon for this step and body count.');
            end
            obj.extend(needed,direction);
            if direction>0, data=obj.Positive; else, data=obj.Negative; end
            first=reshape(data(:,index+1),6,[]);
            if fraction==0
                position=first(1:3,:); velocity=first(4:6,:); return;
            end
            last=reshape(data(:,index+2),6,[]);
            u=fraction; h=direction*obj.GridStep;
            if direction>0, dense=obj.PositiveDense; else, dense=obj.NegativeDense; end
            % Close encounters subdivide a grid cell. Interpolate between
            % accepted internal steps, never across the whole coarse cell.
            if index+1<=numel(dense) && ~isempty(dense{index+1})
                local=dense{index+1}; offset=fraction*obj.GridStep;
                k=find(local.Times<=offset,1,'last');
                k=min(k,numel(local.Times)-1);
                width=local.Times(k+1)-local.Times(k);
                u=(offset-local.Times(k))/width; h=direction*width;
                first=reshape(local.States(:,k),6,[]);
                last=reshape(local.States(:,k+1),6,[]);
            end
            % Rebase the polynomial before combining coefficients. Taking
            % weighted differences of huge global coordinates first creates
            % spurious velocity in otherwise exact uniform translation.
            delta=last(1:3,:)-first(1:3,:);
            firstSlope=h*first(4:6,:); lastSlope=h*last(4:6,:);
            quadratic=3*delta-2*firstSlope-lastSlope;
            cubic=-2*delta+firstSlope+lastSlope;
            position=first(1:3,:)+u*(firstSlope+u*(quadratic+u*cubic));
            velocity=(firstSlope+u*(2*quadratic+3*u*cubic))/h;
        end

        function extend(obj,needed,direction)
            if direction>0, count=obj.PositiveCount; else, count=obj.NegativeCount; end
            if count>=needed, return; end
            if direction>0
                if size(obj.Positive,2)<needed
                    capacity=min(obj.NodeLimit,1024*ceil(needed/1024));
                    obj.reserve(8*numel(obj.Initial)*(capacity-size(obj.Positive,2)));
                    obj.Positive(:,end+1:capacity)=0;
                end
                state=reshape(obj.Positive(:,count),6,[]);
            else
                if size(obj.Negative,2)<needed
                    capacity=min(obj.NodeLimit,1024*ceil(needed/1024));
                    obj.reserve(8*numel(obj.Initial)*(capacity-size(obj.Negative,2)));
                    obj.Negative(:,end+1:capacity)=0;
                end
                state=reshape(obj.Negative(:,count),6,[]);
            end
            for k=count+1:needed
                [state,dense]=obj.advance(state,direction*obj.GridStep);
                if direction>0
                    if ~isempty(dense)
                        obj.reserve(obj.denseBytes(dense)+8*max(0,k-1-numel(obj.PositiveDense)));
                        obj.PositiveDense{k-1}=dense;
                    end
                    obj.Positive(:,k)=state(:); obj.PositiveCount=k;
                else
                    if ~isempty(dense)
                        obj.reserve(obj.denseBytes(dense)+8*max(0,k-1-numel(obj.NegativeDense)));
                        obj.NegativeDense{k-1}=dense;
                    end
                    obj.Negative(:,k)=state(:); obj.NegativeCount=k;
                end
            end
        end

        function [state,dense]=advance(obj,state,duration)
            remaining=abs(duration); direction=sign(duration);
            times=0; states=state(:); dense=[];
            while remaining>eps(abs(duration))*4
                h=direction*min(remaining,obj.safeStep(state));
                if abs(h)<1e-10
                    error('msp:EphemerisStepSize','Celestial encounter requires an unsupported integration step.');
                end
                k1=obj.derivative(state);
                k2=obj.derivative(state+.5*h*k1);
                k3=obj.derivative(state+.5*h*k2);
                k4=obj.derivative(state+h*k3);
                state=state+h/6*(k1+2*k2+2*k3+k4);
                obj.gravity(state(1:3,:));
                remaining=max(0,remaining-abs(h));
                if numel(times)>=2
                    % Guard temporary dense growth before allocating it.
                    obj.checkBudget(8*(numel(times)+1)*(numel(state)+1)+128);
                end
                times(end+1)=abs(duration)-remaining; states(:,end+1)=state(:); %#ok<AGROW>
                if numel(times)>10000
                    error('msp:EphemerisStepSize','Celestial encounter exceeds the supported substep budget.');
                end
            end
            if numel(times)>2, dense=struct('Times',times,'States',states); end
        end

        function bytes=denseBytes(~,dense)
            bytes=8*(numel(dense.Times)+numel(dense.States))+128;
        end

        function checkBudget(obj,bytes)
            if obj.CacheBytes+bytes>obj.CacheLimitBytes
                error('msp:EphemerisHorizon','Celestial ephemeris reached its grid/dense-data cache budget.');
            end
        end

        function reserve(obj,bytes)
            obj.checkBudget(bytes); obj.CacheBytes=obj.CacheBytes+bytes;
        end

        function h=safeStep(obj,state)
            h=obj.GridStep;
            for i=1:numel(obj.Mu)-1
                for j=i+1:numel(obj.Mu)
                    distance=norm(state(1:3,j)-state(1:3,i));
                    speed=norm(state(4:6,j)-state(4:6,i));
                    h=min(h,.03*sqrt(distance^3/(obj.Mu(i)+obj.Mu(j))));
                    if speed>0, h=min(h,.03*distance/speed); end
                end
            end
        end

        function derivative=derivative(obj,state)
            derivative=[state(4:6,:);obj.gravity(state(1:3,:))];
        end

        function acceleration=gravity(obj,position)
            acceleration=zeros(size(position));
            for i=1:numel(obj.Mu)-1
                for j=i+1:numel(obj.Mu)
                    delta=position(:,j)-position(:,i); distance=norm(delta);
                    if ~isfinite(distance) || distance<=obj.Radii(i)+obj.Radii(j)
                        error('msp:CelestialCollision','Celestial bodies %d and %d reached contact.',i,j);
                    end
                    field=delta/distance^3;
                    acceleration(:,i)=acceleration(:,i)+obj.Mu(j)*field;
                    acceleration(:,j)=acceleration(:,j)-obj.Mu(i)*field;
                end
            end
        end
    end
end
