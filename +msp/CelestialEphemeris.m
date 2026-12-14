classdef CelestialEphemeris
    %CELESTIALEPHEMERIS Canonical inertial celestial states and orientations.
    % The provider is explicit: kepler keeps hierarchical two-body motion;
    % nbody evolves all masses mutually using the cached numerical ephemeris.
    methods (Static)
        function states = stateAt(system,time)
            msp.CelestialEphemeris.validTime(time);
            if ~isfield(system,'Dynamics') || ~isfield(system.Dynamics,'Ephemeris') || ...
                    ~ismember(string(system.Dynamics.Ephemeris),["kepler","nbody"])
                error('msp:UnsupportedWorldDynamics','Unknown celestial ephemeris provider.');
            end
            bodies=system.Bodies; ids=string({bodies.Id});
            template=struct('Id',"",'Position',zeros(3,1),'Velocity',zeros(3,1),'Acceleration',zeros(3,1), ...
                'BodyToInertial',eye(3),'AngularVelocityInertial',zeros(3,1),'Radius',0);
            states=repmat(template,1,numel(bodies));
            isNBody=string(system.Dynamics.Ephemeris)=="nbody";
            if isNBody
                [positions,velocities,accelerations]=msp.NBodyEphemeris.stateAt(system,time);
            end
            done=false(1,numel(bodies));
            for pass=1:numel(bodies)
                progress=false;
                for k=1:numel(bodies)
                    if done(k), continue; end
                    body=bodies(k); parent=find(ids==body.ParentId,1);
                    if ~isNBody && body.ParentId~="" && (isempty(parent) || ~done(parent)), continue; end
                    if isNBody
                        r=positions(:,k); v=velocities(:,k); acceleration=accelerations(:,k);
                    elseif isempty(parent)
                        r=body.InitialPosition+time*body.InitialVelocity;
                        v=body.InitialVelocity; acceleration=zeros(3,1);
                    else
                        initialR=body.InitialPosition-bodies(parent).InitialPosition;
                        initialV=body.InitialVelocity-bodies(parent).InitialVelocity;
                        [relativeR,relativeV]=msp.ManeuverPlanner.propagate( ...
                            initialR,initialV,body.Mu+bodies(parent).Mu,time);
                        r=states(parent).Position+relativeR;
                        v=states(parent).Velocity+relativeV;
                        acceleration=states(parent).Acceleration ...
                            -(body.Mu+bodies(parent).Mu)*relativeR/norm(relativeR)^3;
                    end
                    omega=body.Rotation.AngularVelocity; rate=norm(omega);
                    initial=msp.CelestialEphemeris.quaternionMatrix(body.Rotation.Quaternion);
                    increment=eye(3);
                    if rate>0
                        axis=omega/rate; angle=mod(rate*time,2*pi);
                        skew=[0 -axis(3) axis(2);axis(3) 0 -axis(1);-axis(2) axis(1) 0];
                        increment=eye(3)+sin(angle)*skew+(1-cos(angle))*(skew*skew);
                    end
                    rotation=initial*increment;
                    states(k)=struct('Id',body.Id,'Position',r,'Velocity',v,'Acceleration',acceleration, ...
                        'BodyToInertial',rotation,'AngularVelocityInertial',rotation*omega,'Radius',body.Radius);
                    done(k)=true; progress=true;
                end
                if all(done), break; end
                if ~progress, error('msp:InvalidWorldDefinition','Unresolved or cyclic ephemeris hierarchy.'); end
            end
        end

        function [path,period,times] = orbitPath(system,id,time,samples)
            % Kepler: parent-centred osculating conic at the current parent.
            % N-body: actual global-inertial future positions, never forced
            % closed or translated with a display parent. times are absolute
            % epoch offsets for N-body; legacy conic times are relative.
            if nargin<4, samples=181; end
            msp.CelestialEphemeris.validTime(time);
            if ~isnumeric(samples) || ~isreal(samples) || ~isscalar(samples) || ...
                    ~isfinite(samples) || samples<3 || samples>2000 || samples~=fix(samples)
                error('msp:InvalidEphemerisInput','Orbit samples must be an integer from 3 to 2000.');
            end
            ids=string({system.Bodies.Id}); index=find(ids==string(id),1);
            if isempty(index), error('msp:InvalidEphemerisInput','Unknown celestial body %s.',string(id)); end
            body=system.Bodies(index); parent=find(ids==body.ParentId,1);
            path=zeros(3,0); period=Inf; times=zeros(1,0);
            if string(system.Dynamics.Ephemeris)=="nbody"
                period=7200; times=linspace(time,time+period,samples);
                positions=msp.NBodyEphemeris.sampleTimes(system,times);
                path=reshape(positions(:,index,:),3,[]); return;
            end
            if isempty(parent), return; end
            states=msp.CelestialEphemeris.stateAt(system,time);
            r=states(index).Position-states(parent).Position;
            v=states(index).Velocity-states(parent).Velocity;
            mu=body.Mu+system.Bodies(parent).Mu;
            alpha=2/norm(r)-dot(v,v)/mu;
            if alpha>0
                period=2*pi/sqrt(mu*alpha^3); times=linspace(0,period,samples);
            else
                duration=3*sqrt(norm(r)^3/mu); times=linspace(-duration,duration,samples);
            end
            path=zeros(3,samples);
            for k=1:samples
                relative=msp.ManeuverPlanner.propagate(r,v,mu,times(k));
                path(:,k)=states(parent).Position+relative;
            end
        end
    end

    methods (Static,Access=private)
        function validTime(time)
            if ~isnumeric(time) || ~isreal(time) || ~isscalar(time) || ~isfinite(time)
                error('msp:InvalidEphemerisInput','Epoch offset must be a finite scalar in TDB seconds.');
            end
        end

        function rotation = quaternionMatrix(q)
            q=q(:); q=q/norm(q); w=q(1); x=q(2); y=q(3); z=q(4);
            rotation=[1-2*(y*y+z*z),2*(x*y-w*z),2*(x*z+w*y); ...
                2*(x*y+w*z),1-2*(x*x+z*z),2*(y*z-w*x); ...
                2*(x*z-w*y),2*(y*z+w*x),1-2*(x*x+y*y)];
        end
    end
end
