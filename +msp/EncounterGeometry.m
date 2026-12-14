classdef EncounterGeometry
    %ENCOUNTERGEOMETRY Paired future and target-relative first-visit arcs.
    % Rendering may translate RelativePositions to the target's current
    % centre; Positions remain the actual home-relative future trajectory.
    methods (Static)
        function geometry=build(world,result)
            geometry=struct('Times',zeros(1,0),'Positions',zeros(3,0), ...
                'TargetPositions',zeros(3,0),'RelativePositions',zeros(3,0));
            if isempty(result) || ~result.HasEncounter, return; end
            lower=result.SourceEpoch;
            if ~result.StartsInsideSOI
                if ~result.Entry.Valid, return; end
                lower=result.Entry.Time;
            end
            upper=result.EndTime;
            if result.Exit.Valid, upper=min(upper,result.Exit.Time); end
            if ~isfinite(lower) || ~isfinite(upper) || upper<lower, return; end

            % Accepted integration steps adapt to close encounters. Their
            % endpoints and midpoints preserve that local density; retain
            % exact event epochs when reducing to a bounded drawing budget.
            segments=result.Trace.Segments;
            if isempty(segments), times=[lower upper];
            else
                starts=[segments.Time]; ends=starts+[segments.Step].*[segments.Fraction];
                times=[starts (starts+ends)/2 ends];
                times=times(times>=lower & times<=upper);
            end
            mandatory=[lower upper];
            for event=[result.Entry result.Closest result.Exit]
                if event.Valid && event.Time>=lower && event.Time<=upper
                    mandatory(end+1)=event.Time; %#ok<AGROW>
                end
            end
            mandatory=unique(mandatory); times=setdiff(unique(times),mandatory);
            budget=401-numel(mandatory);
            if numel(times)>budget
                times=times(unique(round(linspace(1,numel(times),budget))));
            end
            times=sort([times mandatory]); positions=nan(3,numel(times));
            if ~isempty(segments)
                for k=1:numel(times)
                    tolerance=16*eps(max(1,abs(times(k))));
                    index=find(starts<=times(k)+tolerance & ends>=times(k)-tolerance,1,'last');
                    if isempty(index), continue; end
                    segment=segments(index);
                    theta=max(0,min(segment.Fraction,(times(k)-segment.Time)/segment.Step));
                    coefficients=segment.Coefficients(1:3,:); value=coefficients(:,end);
                    for column=size(coefficients,2)-1:-1:1
                        value=value*theta+coefficients(:,column);
                    end
                    positions(:,k)=value;
                end
            end
            % Boundary events can truncate a dense segment. Use the event's
            % authoritative state at that exact epoch, including source-only
            % traces that terminate before taking an integration step.
            for event=[result.Entry result.Closest result.Exit]
                if event.Valid
                    index=find(times==event.Time,1);
                    if ~isempty(index), positions(:,index)=event.Position(:); end
                end
            end
            if isfield(result,'Positions') && ~isempty(result.Positions)
                index=find(times==result.SourceEpoch,1);
                if ~isempty(index), positions(:,index)=result.Positions(:,1); end
            end
            [centers,radii]=msp.EncounterGeometry.targetStates(world,result.TargetId,times);
            relative=positions-centers;
            tolerance=max(.5,1e-7*radii);
            inside=all(isfinite(positions),1) & vecnorm(relative,2,1)<=radii+tolerance;
            geometry.Times=times(inside);
            geometry.Positions=positions(:,inside);
            geometry.TargetPositions=centers(:,inside);
            geometry.RelativePositions=relative(:,inside);
        end
    end

    methods (Static,Access=private)
        function [centers,radii]=targetStates(world,targetId,times)
            centers=zeros(3,numel(times)); radii=inf(1,numel(times));
            if ~isfield(world,'System'), return; end
            bodies=world.System.Bodies; ids=string({bodies.Id});
            target=find(ids==string(targetId),1);
            home=find(ids==msp.ReferenceFrame.homeId(world),1);
            if isempty(target), error('msp:InvalidEncounter','目标天体不在当前世界中。'); end
            if msp.GravityModel.isNBody(world)
                [positions,velocities]=msp.NBodyEphemeris.sampleTimes(world.System,times);
                centers=reshape(positions(:,target,:)-positions(:,home,:),3,[]);
                template=struct('Id',"",'Position',zeros(3,1),'Velocity',zeros(3,1));
                states=repmat(template,1,numel(bodies));
                for k=1:numel(times)
                    for b=1:numel(bodies)
                        states(b).Id=bodies(b).Id;
                        states(b).Position=positions(:,b,k); states(b).Velocity=velocities(:,b,k);
                    end
                    regions=msp.ReferenceFrame.regions(world,times(k),states);
                    radii(k)=regions(target).Radius;
                end
            else
                for k=1:numel(times)
                    states=msp.CelestialEphemeris.stateAt(world.System,times(k));
                    centers(:,k)=states(target).Position-states(home).Position;
                    regions=msp.ReferenceFrame.regions(world,times(k),states);
                    radii(k)=regions(target).Radius;
                end
            end
        end
    end
end
