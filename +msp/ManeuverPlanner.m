classdef ManeuverPlanner
    %MANEUVERPLANNER Read-only impulsive maneuvers with the active force model.
    % Components are [prograde; radial outward; orbit normal] in m/s.
    % Prograde follows velocity; radial-out is perpendicular to velocity,
    % in the orbit plane, matching the shared six-axis navigation frame.
    % Legacy two-body propagation uses universal variables; configured N-body
    % worlds use the same numerical gravity provider as the actual spacecraft.
    % Reference: https://naif.jpl.nasa.gov/pub/naif/toolkit_docs/C/cspice/prop2b_c.html
    properties (Constant)
        MaximumDelay = 21600
    end
    methods (Static)
        function limit=componentLimit(world)
            % Preserve the compact-world editing range while allowing a
            % transfer injection on a full-size planet.
            limit=max(2000,sqrt(world.Mu/world.Radius));
        end

        function plan = create(snapshot,delaySeconds,components)
            limit=msp.ManeuverPlanner.componentLimit(snapshot.World);
            if ~msp.ManeuverPlanner.scalar(delaySeconds) || delaySeconds<0 || delaySeconds>msp.ManeuverPlanner.MaximumDelay || ...
                    ~isnumeric(components) || ~isreal(components) || numel(components)~=3 || ...
                    any(~isfinite(components(:))) || any(abs(components(:))>limit)
                error('msp:InvalidManeuver','节点延迟须为 0–%g s，各方向 Δv 须在 ±%g m/s 内。', ...
                    msp.ManeuverPlanner.MaximumDelay,limit);
            end
            s=snapshot.State; w=snapshot.World; c=snapshot.Craft;
            if msp.GravityModel.isNBody(w)
                plan=msp.ManeuverPlanner.createNumerical(snapshot,delaySeconds,components);
                plan.ComponentLimit=limit;
                return;
            end
            r=s.r(:); v=s.v(:); components=double(components(:));
            if string(s.phase)~="flight" || norm(r)<=w.Radius+w.AtmosphereHeight
                error('msp:PlanUnavailable','机动规划用于大气外飞行，请先离开发射台和大气层。');
            end
            if norm(cross(r,v))<=1e-10*norm(r)*max(1,norm(v))
                error('msp:PlanUnavailable','当前轨迹几乎为径向运动，无法定义轨道切向与法向。');
            end
            entry=msp.ManeuverPlanner.timeToRadius(r,v,w.Mu,w.Radius+w.AtmosphereHeight);
            if entry<=delaySeconds+1e-8
                error('msp:PlanUnavailable','按当前滑行轨迹，会在到达节点前进入大气或地表。请提前节点。');
            end
            [nodeR,nodeV]=msp.ManeuverPlanner.propagate(r,v,w.Mu,delaySeconds);
            [basis,valid]=msp.NavigationFrame.basis(nodeR,nodeV);
            if ~all(valid)
                error('msp:PlanUnavailable','节点处轨迹退化，无法定义完整机动方向。');
            end
            delta=basis*components; afterV=nodeV+delta;
            if norm(cross(nodeR,afterV))<=1e-10*norm(nodeR)*max(1,norm(afterV))
                error('msp:PlanUnavailable','该机动会形成退化的径向轨迹，请调整切向或法向 Δv。');
            end
            before=msp.ManeuverPlanner.elements(nodeR,nodeV,w.Mu,w.Radius);
            after=msp.ManeuverPlanner.elements(nodeR,afterV,w.Mu,w.Radius);
            coast=zeros(3,129);
            times=linspace(0,delaySeconds,size(coast,2));
            for k=1:numel(times)
                coast(:,k)=msp.ManeuverPlanner.propagate(r,v,w.Mu,times(k));
            end
            [path,truncated,pathTimes]=msp.ManeuverPlanner.traceOrbit(nodeR,afterV,w.Mu,w.Radius);
            reference=msp.ReferenceFrame.describe(w,s.t+delaySeconds,nodeR,nodeV,"");
            [burn,required,fuel,available,budget]=msp.ManeuverPlanner.burnEstimate(s,c,norm(delta));
            plan=struct('Epoch',s.t+delaySeconds,'SourceEpoch',s.t, ...
                'SourcePosition',r,'SourceVelocity',v,'SourceStage',s.stage, ...
                'Position',nodeR,'PreVelocity',nodeV,'DeltaVelocity',delta, ...
                'Components',components,'Basis',basis,'CoastPath',coast,'PlannedPath',path, ...
                'CoastTimes',s.t+times,'PlannedTimes',s.t+delaySeconds+pathTimes, ...
                'Before',before,'After',after,'DeltaVRequired',norm(delta), ...
                'BurnSecondsEstimate',burn,'FuelRequired',required,'FuelAvailable',fuel, ...
                'EngineAvailable',available,'EnoughFuel',required<=fuel+1e-9, ...
                'AvailableDeltaV',budget,'PreviewTruncated',truncated, ...
                'IntersectsAtmosphere',isfinite(msp.ManeuverPlanner.timeToRadius( ...
                    nodeR,afterV,w.Mu,w.Radius+w.AtmosphereHeight)), ...
                'ImpactsSurface',isfinite(msp.ManeuverPlanner.timeToRadius( ...
                    nodeR,afterV,w.Mu,w.Radius)), ...
                'PredictionModel',"two-body",'ReferenceBodyId',reference.Id, ...
                'ReferenceBodyName',reference.Name);
            plan.ComponentLimit=limit;
        end

        function [position,velocity] = propagate(r,v,mu,dt)
            % Universal f/g solution, with safeguarded Newton iteration.
            % Length/time scaling avoids mixing very large SI magnitudes.
            if ~msp.ManeuverPlanner.scalar(mu) || mu<=0 || ~msp.ManeuverPlanner.scalar(dt) || ...
                    ~isnumeric(r) || ~isnumeric(v) || ~isreal(r) || ~isreal(v) || ...
                    numel(r)~=3 || numel(v)~=3 || any(~isfinite([r(:);v(:)])) || norm(r)==0
                error('msp:InvalidManeuver','无效的二体传播初值。');
            end
            r=double(r(:)); v=double(v(:));
            if dt==0, position=r; velocity=v; return; end
            signTime=sign(dt); v=v*signTime;
            scale=norm(r); speed=sqrt(mu/scale); time=scale/speed;
            unitR=r/scale; unitV=v/speed; tau=abs(dt)/time;
            alpha=2-dot(unitV,unitV); radial=dot(unitR,unitV);
            if alpha>0
                period=2*pi/alpha^1.5;
                tau=mod(tau,period);
            end
            if tau<1e-14, position=r; velocity=v*signTime; return; end
            low=0; high=min(1,max(tau,1e-8));
            for k=1:80
                value=msp.ManeuverPlanner.keplerEquation(high,alpha,radial,tau);
                if value>=0, break; end
                high=2*high;
            end
            if ~(value>=0)
                error('msp:PlanUnavailable','二体传播超出可计算范围，请缩短节点延迟。');
            end
            x=min(tau,high); converged=false;
            for k=1:90
                [value,derivative]=msp.ManeuverPlanner.keplerEquation(x,alpha,radial,tau);
                if abs(value)<=2e-13*max(1,tau)
                    converged=true; break;
                end
                if value>0, high=x; else, low=x; end
                candidate=x-value/derivative;
                if ~isfinite(candidate) || candidate<=low || candidate>=high
                    candidate=(low+high)/2;
                end
                x=candidate;
            end
            if ~converged
                error('msp:PlanUnavailable','二体传播未收敛，请缩短节点延迟。');
            end
            [C,S]=msp.ManeuverPlanner.stumpff(alpha*x*x);
            f=1-x*x*C; g=tau-x*x*x*S;
            propagated=f*unitR+g*unitV; radius=norm(propagated);
            fdot=(alpha*x*x*x*S-x)/radius; gdot=1-x*x*C/radius;
            position=scale*propagated;
            velocity=signTime*speed*(fdot*unitR+gdot*unitV);
            if any(~isfinite([position;velocity])) || radius<=1e-12
                error('msp:PlanUnavailable','二体传播遇到奇异轨迹。');
            end
        end

        function orbit = elements(r,v,mu,radius)
            r=r(:); v=v(:); distance=norm(r); h=cross(r,v); hn=norm(h);
            eccentricity=norm(cross(v,h)/mu-r/distance);
            parameter=hn^2/mu; energy=dot(v,v)/2-mu/distance;
            periapsis=parameter/(1+eccentricity)-radius;
            apoapsis=Inf; period=Inf;
            if energy<0
                a=-mu/(2*energy);
                apoapsis=a*(1+eccentricity)-radius;
                period=2*pi*sqrt(a^3/mu);
            end
            inclination=acosd(max(-1,min(1,h(3)/max(hn,realmin))));
            orbit=struct('Apoapsis',apoapsis,'Periapsis',periapsis, ...
                'InclinationDeg',inclination,'Eccentricity',eccentricity, ...
                'Period',period);
        end

        function duration=boundaryTime(r,v,mu,radius)
            % First forward incoming crossing of a central body's sphere.
            % Shared by the analytic planner and its displayed coast arc.
            duration=msp.ManeuverPlanner.timeToRadius(r(:),v(:),mu,radius);
        end
    end

    methods (Static,Access=private)
        function plan=createNumerical(snapshot,delaySeconds,components)
            s=snapshot.State; w=snapshot.World; c=snapshot.Craft;
            r=s.r(:); v=s.v(:); components=double(components(:));
            boundary=msp.TrajectoryPredictor.boundaryAt(w,s.t,r);
            if string(s.phase)~="flight" || boundary.Kind~="none"
                error('msp:PlanUnavailable','机动规划用于大气外飞行，请先离开发射台和大气层。');
            end
            referenceId="";
            if isfield(s,'referenceBodyId'), referenceId=string(s.referenceBodyId); end
            referenceId=msp.ReferenceFrame.select(w,s.t,r,referenceId);
            currentReference=msp.ReferenceFrame.describe(w,s.t,r,v,referenceId);
            [~,valid]=msp.NavigationFrame.basis(currentReference.Position,currentReference.Velocity);
            if ~all(valid)
                error('msp:PlanUnavailable','当前轨迹几乎为径向运动，无法定义轨道切向与法向。');
            end
            coast=msp.TrajectoryPredictor.propagate(w,s.t,r,v,delaySeconds,struct('Samples',129));
            if coast.Event.Kind~="none"
                error('msp:PlanUnavailable','到达节点前将进入 %s 的大气或地表，请提前节点。',coast.Event.BodyName);
            end
            nodeR=coast.EndPosition; nodeV=coast.EndVelocity;
            % Follow reference transitions along the unburned trajectory,
            % so an encounter's node frame belongs to the encountered body.
            for k=2:numel(coast.Times)
                referenceId=msp.ReferenceFrame.select(w,coast.Times(k),coast.Positions(:,k),referenceId);
            end
            reference=msp.ReferenceFrame.describe(w,s.t+delaySeconds,nodeR,nodeV,referenceId);
            nodeRelativeR=reference.Position; nodeRelativeV=reference.Velocity;
            [basis,valid]=msp.NavigationFrame.basis(nodeRelativeR,nodeRelativeV);
            if ~all(valid)
                error('msp:PlanUnavailable','节点处轨迹退化，无法定义完整机动方向。');
            end
            delta=basis*components; afterV=nodeV+delta;
            afterRelativeV=nodeRelativeV+delta;
            if norm(cross(nodeRelativeR,afterRelativeV))<=1e-10*norm(nodeRelativeR)*max(1,norm(afterRelativeV))
                error('msp:PlanUnavailable','该机动会形成退化的径向轨迹，请调整切向或法向 Δv。');
            end
            before=msp.ManeuverPlanner.elements(nodeRelativeR,nodeRelativeV,reference.World.Mu,reference.World.Radius);
            after=msp.ManeuverPlanner.elements(nodeRelativeR,afterRelativeV,reference.World.Mu,reference.World.Radius);
            duration=msp.TrajectoryPredictor.horizon(reference.World,nodeRelativeR,afterRelativeV);
            future=msp.TrajectoryPredictor.propagate(w,s.t+delaySeconds,nodeR,afterV,duration);
            [burn,required,fuel,available,budget]=msp.ManeuverPlanner.burnEstimate(s,c,norm(delta));
            plan=struct('Epoch',s.t+delaySeconds,'SourceEpoch',s.t, ...
                'SourcePosition',r,'SourceVelocity',v,'SourceStage',s.stage, ...
                'Position',nodeR,'PreVelocity',nodeV,'DeltaVelocity',delta, ...
                'Components',components,'Basis',basis,'CoastPath',coast.Positions, ...
                'PlannedPath',future.Positions,'CoastTimes',coast.Times,'PlannedTimes',future.Times, ...
                'Before',before,'After',after,'DeltaVRequired',norm(delta), ...
                'BurnSecondsEstimate',burn,'FuelRequired',required,'FuelAvailable',fuel, ...
                'EngineAvailable',available,'EnoughFuel',required<=fuel+1e-9, ...
                'AvailableDeltaV',budget,'PreviewTruncated',true, ...
                'IntersectsAtmosphere',future.Event.Kind=="atmosphere", ...
                'ImpactsSurface',future.Event.Kind=="surface", ...
                'PredictionModel',"nbody",'ReferenceBodyId',reference.Id,'ReferenceBodyName',reference.Name, ...
                'PredictedEvent',future.Event,'PreviewDuration',future.EndTime-(s.t+delaySeconds));
        end

        function tf = scalar(value)
            tf=isnumeric(value) && isreal(value) && isscalar(value) && isfinite(value);
        end

        function [value,derivative] = keplerEquation(x,alpha,radial,tau)
            z=alpha*x*x;
            if z < -2500
                value=Inf; derivative=Inf; return;
            end
            [C,S]=msp.ManeuverPlanner.stumpff(z);
            value=radial*x*x*C+(1-alpha)*x*x*x*S+x-tau;
            derivative=radial*x*(1-z*S)+(1-alpha)*x*x*C+1;
        end

        function [C,S] = stumpff(z)
            if abs(z)<1e-4
                C=.5-z/24+z^2/720-z^3/40320+z^4/3628800;
                S=1/6-z/120+z^2/5040-z^3/362880+z^4/39916800;
            elseif z>0
                root=sqrt(z); C=2*sin(root/2)^2/z; S=(root-sin(root))/root^3;
            else
                root=sqrt(-z); C=2*sinh(root/2)^2/(-z); S=(sinh(root)-root)/root^3;
            end
        end

        function duration = timeToRadius(r,v,mu,boundary)
            % Analytic first future incoming radius crossing. Unlike a
            % sampled coast path this cannot miss a brief periapsis passage.
            distance=norm(r); h=cross(r,v); parameter=dot(h,h)/mu;
            eccentricity=norm(cross(v,h)/mu-r/distance);
            periapsis=parameter/(1+eccentricity);
            duration=Inf;
            if distance<=boundary, duration=0; return; end
            if periapsis>=boundary || eccentricity<1e-10, return; end
            alpha=2/distance-dot(v,v)/mu;
            rv=dot(r,v);
            if alpha*distance>1e-8
                a=1/alpha;
                currentE=atan2(rv/(eccentricity*sqrt(mu*a)), ...
                    (1-distance/a)/eccentricity);
                currentM=mod(currentE-eccentricity*sin(currentE),2*pi);
                targetE=2*pi-acos(max(-1,min(1,(1-boundary/a)/eccentricity)));
                targetM=targetE-eccentricity*sin(targetE);
                duration=mod(targetM-currentM,2*pi)*sqrt(a^3/mu);
            elseif alpha*distance < -1e-8
                a=1/alpha;
                currentH=asinh(rv/(eccentricity*sqrt(-mu*a)));
                currentM=eccentricity*sinh(currentH)-currentH;
                targetH=-acosh(max(1,(1-boundary/a)/eccentricity));
                targetM=eccentricity*sinh(targetH)-targetH;
                value=(targetM-currentM)*sqrt((-a)^3/mu);
                if value>=0, duration=value; end
            else
                if parameter<=1e-12*distance
                    % Barker's anomaly is undefined on the limiting radial
                    % parabola; integrate dr/dt = -sqrt(2*mu/r) directly.
                    if rv<0
                        duration=sqrt(2)/(3*sqrt(mu))*(distance^1.5-boundary^1.5);
                    end
                    return;
                end
                cosine=parameter/distance-1;
                sine=rv/distance*sqrt(parameter/mu);
                D=sine/(1+cosine);
                targetD=-sqrt(max(0,2*boundary/parameter-1));
                value=.5*sqrt(parameter^3/mu)*(targetD+targetD^3/3-D-D^3/3);
                if value>=0, duration=value; end
            end
        end

        function [points,truncated,times] = traceOrbit(r,v,mu,radius)
            h=cross(r,v); normal=h/norm(h); parameter=dot(h,h)/mu;
            evec=cross(v,h)/mu-r/norm(r); eccentricity=norm(evec);
            if eccentricity>1e-9, peri=evec/eccentricity; else, peri=r/norm(r); end
            side=cross(normal,peri);
            start=atan2(dot(r,side),dot(r,peri));
            finish=start+2*pi; truncated=false;
            maximum=max(12*radius,1.2*norm(r));
            alpha=2/norm(r)-dot(v,v)/mu;
            if alpha<=0 || parameter/(1-eccentricity)>maximum
                % Follow the forward arc only, ending at a finite outward
                % radius. An unbound orbit must never be drawn as a loop.
                finish=acos(max(-1,min(1,(parameter/maximum-1)/max(eccentricity,eps))));
                if alpha>0 && finish<=start, finish=finish+2*pi; end
                truncated=true;
            end
            impact=msp.ManeuverPlanner.timeToRadius(r,v,mu,radius);
            if isfinite(impact)
                impactPosition=msp.ManeuverPlanner.propagate(r,v,mu,impact);
                impactAngle=atan2(dot(impactPosition,side),dot(impactPosition,peri));
                if impactAngle<start-1e-10, impactAngle=impactAngle+2*pi; end
                if impactAngle<=finish
                    finish=impactAngle; truncated=false;
                end
            end
            angle=linspace(start,finish,321);
            distances=parameter./(1+eccentricity*cos(angle));
            points=(peri*cos(angle)+side*sin(angle)).*distances;
            points(:,1)=r;
            % Roundoff at a surface intersection must not put the last
            % preview vertex below the ideal spherical surface.
            lengths=vecnorm(points,2,1);
            below=lengths<radius;
            points(:,below)=points(:,below).*(radius./lengths(below));
            % Match each geometric vertex to its absolute flight time in
            % the caller; picking must not treat true anomaly as time.
            if alpha*norm(r)>1e-8
                anomaly=unwrap(atan2(sqrt(max(0,1-eccentricity^2))*sin(angle), ...
                    eccentricity+cos(angle)));
                times=(anomaly-eccentricity*sin(anomaly))/sqrt(mu*alpha^3);
            elseif alpha*norm(r)<-1e-8
                anomaly=asinh(sqrt(max(0,eccentricity^2-1))*sin(angle)./ ...
                    (1+eccentricity*cos(angle)));
                times=(eccentricity*sinh(anomaly)-anomaly)/sqrt(mu*(-alpha)^3);
            else
                anomaly=tan(angle/2);
                times=.5*sqrt(parameter^3/mu)*(anomaly+anomaly.^3/3);
            end
            times=times-times(1);
            if isfinite(impact) && abs(finish-impactAngle)<1e-10
                times(end)=impact;
            end
        end

        function [seconds,required,fuel,available,budget] = burnEstimate(s,c,deltaV)
            mass=c.PayloadMass+msp.PayloadFairing.mass(c,s);
            if isfield(s,'rcsFuel'), mass=mass+s.rcsFuel; end
            if s.stage<=2, mass=mass+c.Dry2+s.fuel(2); end
            if s.stage==1, mass=mass+c.Dry1+s.fuel(1); end
            fuel=0; available=false; budget=0; seconds=Inf; required=Inf;
            if s.stage<=2
                thrusts=[c.Thrust1 c.Thrust2]; impulses=[c.Isp1 c.Isp2];
                thrust=thrusts(s.stage); exhaust=9.80665*impulses(s.stage);
                fuel=s.fuel(s.stage); available=thrust>0 && fuel>0;
                required=-mass*expm1(-deltaV/exhaust);
                budget=exhaust*log(mass/(mass-fuel));
                if available, seconds=required/(thrust/exhaust); end
            end
            if deltaV==0, seconds=0; required=0; end
        end
    end
end
