classdef LiveEncounterPreview < handle
    %LIVEENCOUNTERPREVIEW Rate-limited encounter arcs for both map forecasts.
    % This renderer consumes existing dense trajectories; it never changes
    % flight state, constructs a maneuver, or integrates spacecraft motion.
    properties (SetAccess=private)
        Results = struct('Channel',{},'RouteIndex',{},'TargetId',{},'Encounter',{})
        Revision = 0
        LastError = ""
        Pending = false
    end
    properties (Access=private)
        Parent
        Entries = struct('Channel',{},'RouteIndex',{},'RouteKey',{},'TargetId',{},'Overlay',{},'Encounter',{})
        CachedTraces = {[],[]}
        World = []
        Stage = NaN
        Phase = ""
        LastEpoch = -Inf
        LastRefresh = -Inf
        Clock
        RefreshSeconds = .5
        PickingEnabled = true
    end
    methods
        function obj=LiveEncounterPreview(parent,options)
            if nargin<2, options=struct(); end
            obj.Parent=parent; obj.Clock=tic;
            if isfield(options,'RefreshSeconds')
                value=options.RefreshSeconds;
                if ~isnumeric(value) || ~isreal(value) || ~isscalar(value) || ~isfinite(value) || value<0
                    error('msp:InvalidEncounter','实时交会刷新间隔须为非负有限数值。');
                end
                obj.RefreshSeconds=value;
            end
        end

        function points=update(obj,snapshot,actualTrace,maneuverTrace,wallSeconds)
            if nargin<4, maneuverTrace=[]; end
            if nargin<5, wallSeconds=toc(obj.Clock); end
            points=zeros(3,0); s=snapshot.State; obj.Pending=false;
            resetNeeded=~isequaln(obj.World,snapshot.World) || s.stage~=obj.Stage || ...
                string(s.phase)~=obj.Phase || s.t<obj.LastEpoch;
            if resetNeeded
                obj.reset(); obj.World=snapshot.World; obj.Stage=s.stage; obj.Phase=string(s.phase);
            end
            obj.LastEpoch=s.t;
            if string(s.phase)~="flight" || ~obj.executableWorld(snapshot.World), return; end
            channels=["actual","maneuver"]; traces={actualTrace,maneuverTrace};
            changed=false(1,2);
            for k=1:2
                if isempty(traces{k})
                    obj.clearChannel(channels(k)); obj.CachedTraces{k}=[];
                else
                    changed(k)=~isequaln(traces{k},obj.CachedTraces{k});
                end
            end
            if any(changed) && wallSeconds-obj.LastRefresh>=obj.RefreshSeconds
                obj.LastError="";
                for k=find(changed)
                    try
                        encounters=obj.analyze(snapshot.World,traces{k},channels(k));
                        obj.replaceChannel(channels(k),encounters);
                        obj.CachedTraces{k}=traces{k};
                    catch ex
                        % Keep the last complete display during a pending
                        % refresh. Physical application uses separate, fresh
                        % TransferGuidance results and never this cache.
                        obj.LastError=string(ex.message);
                    end
                end
                obj.LastRefresh=wallSeconds;
            end
            for k=1:2
                obj.Pending=obj.Pending || (~isempty(traces{k}) && ~isequaln(traces{k},obj.CachedTraces{k}));
            end
            for k=1:numel(obj.Entries)
                channelIndex=1; if obj.Entries(k).Channel=="maneuver", channelIndex=2; end
                obj.Entries(k).Overlay.setPickEnabled(obj.PickingEnabled && isequaln(traces{channelIndex},obj.CachedTraces{channelIndex}));
                points=[points obj.Entries(k).Overlay.update(snapshot)]; %#ok<AGROW>
            end
        end

        function acceptForecast(obj,snapshot,actual,maneuver,actualEncounters,maneuverEncounters)
            obj.World=snapshot.World; obj.Stage=snapshot.State.stage;
            obj.Phase=string(snapshot.State.phase); obj.LastEpoch=snapshot.State.t;
            obj.replaceChannel("actual",actualEncounters);
            obj.replaceChannel("maneuver",maneuverEncounters);
            obj.CachedTraces={actual,maneuver}; obj.LastRefresh=toc(obj.Clock);
            obj.Pending=false; obj.LastError="";
        end

        function points=updateCached(obj,snapshot,enabled)
            % A worker already analyzed this generation. Only body-relative
            % presentation and current selectable time bounds change here.
            obj.PickingEnabled=logical(enabled); points=zeros(3,0);
            for k=1:numel(obj.Entries)
                obj.Entries(k).Overlay.setPickEnabled(obj.PickingEnabled);
                points=[points obj.Entries(k).Overlay.update(snapshot)]; %#ok<AGROW>
            end
        end

        function ready=readyToRefresh(obj)
            ready=obj.Pending && toc(obj.Clock)-obj.LastRefresh>=obj.RefreshSeconds;
        end

        function setPickEnabled(obj,enabled)
            obj.PickingEnabled=logical(enabled);
            if ~obj.PickingEnabled
                for k=1:numel(obj.Entries), obj.Entries(k).Overlay.setPickEnabled(false); end
            end
        end

        function [epoch,hit,routeIndex,distance]=pickRoute(obj,mouse,camera,viewport,now,maxPixels)
            if nargin<6, maxPixels=12; end
            epoch=NaN; hit=false; routeIndex=0; distance=Inf;
            if ~obj.PickingEnabled, return; end
            for k=1:numel(obj.Entries)
                [candidate,found,index,gap]=obj.Entries(k).Overlay.pickRoute(mouse,camera,viewport,now,maxPixels);
                if found && (gap<distance || (abs(gap-distance)<1e-9 && candidate<epoch))
                    epoch=candidate; hit=true; routeIndex=index; distance=gap;
                end
            end
        end

        function reset(obj)
            for k=1:numel(obj.Entries), delete(obj.Entries(k).Overlay); end
            obj.Entries=struct('Channel',{},'RouteIndex',{},'RouteKey',{},'TargetId',{},'Overlay',{},'Encounter',{});
            obj.Results=struct('Channel',{},'RouteIndex',{},'TargetId',{},'Encounter',{});
            obj.CachedTraces={[],[]}; obj.World=[]; obj.Stage=NaN; obj.Phase="";
            obj.LastEpoch=-Inf; obj.LastRefresh=-Inf; obj.LastError=""; obj.Pending=false;
            obj.Revision=obj.Revision+1;
        end

        function delete(obj)
            obj.reset();
        end
    end
    methods (Access=private)
        function clearChannel(obj,channel)
            selected=string({obj.Entries.Channel})==channel;
            if ~any(selected), return; end
            for k=find(selected), delete(obj.Entries(k).Overlay); end
            obj.Entries(selected)=[]; obj.publish(); obj.Revision=obj.Revision+1;
        end

        function replaceChannel(obj,channel,encounters)
            keys=string({encounters.RouteKey})+"|"+string({encounters.TargetId});
            selected=string({obj.Entries.Channel})==channel;
            existingKeys=string({obj.Entries.RouteKey})+"|"+string({obj.Entries.TargetId});
            obsolete=selected & ~ismember(existingKeys,keys);
            for k=find(obsolete), delete(obj.Entries(k).Overlay); end
            obj.Entries(obsolete)=[];
            color=[.30 .86 .95]; label="当前轨道 · ";
            if channel=="maneuver", color=[1 .66 .20]; label="机动轨道 · "; end
            for k=1:numel(encounters)
                result=encounters(k);
                existing=find(string({obj.Entries.RouteKey})==result.RouteKey & ...
                    string({obj.Entries.TargetId})==result.TargetId,1);
                if isempty(existing)
                    prefix="msp-live-"+channel;
                    if result.RouteTagged
                        prefix=prefix+"-r"+string(result.RouteIndex);
                        label="机动 "+string(result.RouteIndex)+" · ";
                    end
                    options=struct('Color',color,'TagPrefix',prefix+"-"+result.TargetId, ...
                        'ChannelLabel',label,'Clickable',true,'ShowLabels',false);
                    overlay=msp.EncounterOverlay(obj.Parent,options);
                    obj.Entries(end+1)=struct('Channel',channel,'RouteIndex',result.RouteIndex, ...
                        'RouteKey',result.RouteKey,'TargetId',result.TargetId, ...
                        'Overlay',overlay,'Encounter',result);
                    existing=numel(obj.Entries);
                end
                geometry=[];
                if isfield(result,'DisplayGeometry'), geometry=result.DisplayGeometry; end
                obj.Entries(existing).Overlay.setEncounter(result,geometry);
                obj.Entries(existing).Encounter=result;
            end
            obj.publish(); obj.Revision=obj.Revision+1;
        end

        function publish(obj)
            obj.Results=struct('Channel',{},'RouteIndex',{},'TargetId',{},'Encounter',{});
            for k=1:numel(obj.Entries)
                entry=obj.Entries(k);
                obj.Results(end+1)=struct('Channel',entry.Channel,'RouteIndex',entry.RouteIndex,'TargetId',entry.TargetId, ...
                    'Encounter',entry.Encounter);
            end
        end
    end
    methods (Static)
        function encounters=computeEncounters(world,input,channel)
            encounters=struct('TargetId',{},'RouteKey',{});
            if isempty(input) || ~msp.LiveEncounterPreview.executableWorld(world), return; end
            encounters=msp.LiveEncounterPreview.analyze(world,input,channel);
            % Finish dense SOI sampling on the worker too. Publishing a
            % result on the UI thread only translates these cached points
            % to the target's current position and updates pick metadata.
            for k=1:numel(encounters)
                encounters(k).DisplayGeometry=msp.EncounterGeometry.build(world,encounters(k));
            end
        end
    end
    methods (Static,Access=private)
        function yes=executableWorld(world)
            % Lightweight celestial render fixtures have no ephemeris. They
            % remain valid scene inputs and should simply show no live arcs.
            yes=isfield(world,'System') && isfield(world.System,'Dynamics') && ...
                isfield(world.System.Dynamics,'Ephemeris') && isfield(world.System,'Bodies');
        end

        function encounters=analyze(world,input,channel)
            encounters=struct('TargetId',{},'RouteKey',{});
            routeTagged=iscell(input) || (isstruct(input) && isfield(input,'Trace'));
            if iscell(input)
                sources=input;
            elseif isstruct(input) && isfield(input,'Trace')
                sources={input.Trace};
            else
                sources={input};
            end
            for route=1:numel(sources)
                trace=sources{route};
                if isstruct(trace) && isfield(trace,'Trace'), trace=trace.Trace; end
                found=msp.LiveEncounterPreview.analyzeSegment(world,trace,channel,route,routeTagged);
                if ~isempty(found)
                    if isempty(encounters), encounters=found;
                    else, encounters=[encounters found]; end %#ok<AGROW>
                end
            end
        end

        function candidates=reachableBodies(world,trace,regions,candidates)
            % Bound the same dense spacecraft polynomials, Hermite body
            % trajectories, and endpoint SOI radii used by analyzeTrace.
            % A separation on even one axis rules out the entire segment.
            segments=trace.Segments;
            degrees=arrayfun(@(segment)size(segment.Coefficients,2),segments);
            if isempty(candidates) || any(degrees~=degrees(1)), return; end
            start=[segments.Time]; h=[segments.Step]; n=numel(start);
            [epochs,~,map]=unique([start start+h]); left=map(1:n); right=map(n+1:end);
            [p,v]=msp.NBodyEphemeris.sampleTimes(world.System,epochs);
            home=find(string({regions.Id})==msp.ReferenceFrame.homeId(world),1);
            p=p-p(:,home,:); v=v-v(:,home,:);
            soi=zeros(numel(regions),numel(epochs));
            for k=1:numel(epochs)
                sample=msp.ReferenceFrame.regions(world,epochs(k));
                soi(:,k)=[sample.Radius].';
            end
            coeff=cat(3,segments.Coefficients);
            origin=reshape(coeff(1:3,1,:),3,n);
            low=origin+reshape(sum(min(coeff(1:3,2:end,:),0),2),3,n);
            high=origin+reshape(sum(max(coeff(1:3,2:end,:),0),2),3,n);
            possible=false(size(candidates));
            for k=1:numel(candidates)
                body=candidates(k);
                if norm(trace.Positions(:,1)-regions(body).Center)<=regions(body).Radius
                    possible(k)=true; continue;
                end
                % A cubic Hermite segment lies inside the convex hull of
                % these four Bezier control points. SOI radius is linear
                % between endpoints in the detailed event detector.
                a=reshape(p(:,body,left),3,n); b=reshape(p(:,body,right),3,n);
                u=a+reshape(v(:,body,left),3,n).*(h/3);
                w=b-reshape(v(:,body,right),3,n).*(h/3);
                radius=max(soi(body,left),soi(body,right));
                % Allow floating-point roundoff at touching bounds.
                pad=64*eps(max(1,max(abs([a(:);b(:);u(:);w(:);low(:);high(:)]))));
                lower=min(min(a,b),min(u,w))-radius-pad;
                upper=max(max(a,b),max(u,w))+radius+pad;
                possible(k)=any(all(low<=upper & high>=lower,1));
            end
            candidates=candidates(possible);
        end

        function encounters=analyzeSegment(world,trace,channel,route,tagged)
            encounters=struct('TargetId',{},'RouteKey',{});
            required={'Times','Positions','Velocities','EndTime','Segments','Event'};
            if ~isstruct(trace) || ~isscalar(trace) || ~all(isfield(trace,required)) || isempty(trace.Times)
                return;
            end
            regions=msp.ReferenceFrame.regions(world,trace.Times(1));
            routeIndex=route; if channel=="actual", routeIndex=0; end
            if isfield(trace,'RouteIndex'), routeIndex=trace.RouteIndex; end
            minimum=trace.Times(1); maximum=trace.EndTime;
            if isfield(trace,'DisplayEndTime'), maximum=min(maximum,trace.DisplayEndTime); end
            if isfield(trace,'PickMinEpoch'), minimum=max(minimum,trace.PickMinEpoch); end
            if isfield(trace,'PickMaxEpoch'), maximum=min(maximum,trace.PickMaxEpoch); end
            home=msp.ReferenceFrame.homeId(world);
            candidates=find(isfinite([regions.Radius]));
            if msp.GravityModel.isNBody(world) && ~isempty(trace.Segments)
                candidates=msp.LiveEncounterPreview.reachableBodies(world,trace,regions,candidates);
            end
            for index=candidates
                if regions(index).Id==home && ...
                        norm(trace.Positions(:,1)-regions(index).Center)<=regions(index).Radius
                    continue; % The initial home coast is already drawn.
                end
                metadata=struct('PlanApplied',channel=="maneuver",'NodeEpoch',NaN);
                if channel=="maneuver", metadata.NodeEpoch=trace.Times(1); end
                result=msp.EncounterPredictor.analyzeTrace(world,trace.Times(1),trace,regions(index).Id,metadata);
                if result.HasEncounter
                    result.RouteIndex=routeIndex; result.RouteKey=channel+":"+string(routeIndex);
                    result.RouteTagged=tagged && channel=="maneuver";
                    result.PickChannel=channel; result.PickMinEpoch=minimum; result.PickMaxEpoch=maximum;
                    if isempty(encounters), encounters=result;
                    else, encounters(end+1)=result; end %#ok<AGROW>
                end
            end
        end
    end
end
