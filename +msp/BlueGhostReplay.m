classdef BlueGhostReplay
    %BLUEGHOSTREPLAY Offline Blue Ghost Mission 1 history in geocentric ECLIPJ2000.
    % Times are UTC seconds after liftoff (reported to the minute).
    % State vectors use metres and metres per second. No SPICE installation
    % or network connection is needed to play the sampled trajectory.
    methods (Static)
        function data = data()
            persistent cached
            if isempty(cached)
                root = fileparts(fileparts(mfilename('fullpath')));
                raw = load(fullfile(root,'missions','blue-ghost-1.mat'));
                epoch = datetime(2025,1,15,6,11,0,'TimeZone','UTC');
                data = struct('Id',"blue-ghost-1",'Name',"蓝色幽灵 1 号", ...
                    'StartUTC',epoch,'LaunchUTC',epoch,'SeparationUTC',epoch+minutes(66), ...
                    'EndTime',raw.times(end),'Times',raw.times(:), ...
                    'Position',raw.probe(:,1:3),'Velocity',raw.probe(:,4:6), ...
                    'MoonPosition',raw.moon(:,1:3),'MoonVelocity',raw.moon(:,4:6), ...
                    'LaunchMoon',raw.launchMoon(:),'PredictionTime',raw.predictionTime, ...
                    'DescentTime',raw.descentTime, ...
                    'LandingLatitudeDeg',18.56213,'LandingLongitudeDeg',61.80998, ...
                    'Source',"NASA PDS CLPS / JPL NAIF · Firefly Aerospace", ...
                    'SourceURL',"https://naif.jpl.nasa.gov/pub/naif/pds/pds4/clps/clps_spice/spice_kernels/spk/", ...
                    'TimelineURL',"https://fireflyspace.com/news/blue-ghost-mission-1-live-updates/", ...
                    'Fidelity',"巡航与动力下降使用重建轨迹；下降前约七小时使用任务方的预报弧。升空至首个轨迹样本仅显示事件。");
                file = fullfile(root,'worlds','solar-system','blue-ghost-1.json');
                manifest = jsondecode(fileread(file));
                data.Events = msp.BlueGhostReplay.timeline(data,manifest.Missions.HistoricalReference.Events);
                cached = data;
            else
                data = cached;
            end
        end

        function state = sample(t)
            data = msp.BlueGhostReplay.data();
            validateattributes(t,{'numeric'},{'real','finite','scalar','>=',0,'<=',data.EndTime});
            tracked = t >= data.Times(1);
            if tracked
                index = min(find(data.Times <= t,1,'last'),numel(data.Times)-1);
                times = data.Times(index:index+1);
                [p,v] = msp.BlueGhostReplay.hermite(t,times, ...
                    data.Position(index:index+1,:),data.Velocity(index:index+1,:));
                moonP = data.MoonPosition(index:index+1,:);
                moonV = data.MoonVelocity(index:index+1,:);
            else
                p = nan(3,1);
                v = nan(3,1);
                times = [0; data.Times(1)];
                moonP = [data.LaunchMoon(1:3).'; data.MoonPosition(1,:)];
                moonV = [data.LaunchMoon(4:6).'; data.MoonVelocity(1,:)];
            end
            [mp,mv] = msp.BlueGhostReplay.hermite(t,times,moonP,moonV);
            eventIndex = find([data.Events.Time] <= t,1,'last');
            state = struct('Time',t,'UTC',data.StartUTC+seconds(t),'EventIndex',eventIndex, ...
                'HasTracking',tracked,'Position',p,'Velocity',v,'MoonPosition',mp,'MoonVelocity',mv);
        end
    end

    methods (Static,Access=private)
        function events = timeline(data,steps)
            for k = numel(steps):-1:1
                marker = string(steps(k).ReplayTime);
                switch marker
                    case "first-track", t = data.Times(1);
                    case "predicted-arc", t = data.PredictionTime;
                    case "powered-descent", t = data.DescentTime;
                    case "touchdown", t = data.EndTime;
                    otherwise
                        utc = datetime(marker,'InputFormat',"yyyy-MM-dd'T'HH:mm:ss",'TimeZone','UTC');
                        t = seconds(utc-data.StartUTC);
                end
                events(k) = struct('Time',t,'UTC',data.StartUTC+seconds(t), ...
                    'Name',string(steps(k).Name),'Description',string(steps(k).Description), ...
                    'Precision',string(steps(k).Precision));
            end
        end

        function [p,v] = hermite(t,times,positions,velocities)
            dt = diff(times);
            u = (t-times(1))/dt;
            delta = positions(2,:) - positions(1,:);
            va = velocities(1,:);
            vb = velocities(2,:);
            p = (positions(1,:) + u^2*(3-2*u)*delta ...
                + dt*(u*(1-u)^2*va + u^2*(u-1)*vb)).';
            v = (6*u*(1-u)/dt*delta + (1-u)*(1-3*u)*va + u*(3*u-2)*vb).';
        end
    end
end
