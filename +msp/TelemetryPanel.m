classdef TelemetryPanel < handle
    % Rolling flight-time traces, with severity recorded at sampling time.
    properties (Access=private)
        Labels
        Axes = gobjects(1,4)
        Fills = gobjects(1,4)
        Traces = gobjects(4,3)
        Dots = gobjects(1,4)
        Limits = gobjects(2,2)
        LimitLabels = gobjects(2,2)
        Colors
        NormalText
        Samples = zeros(0,7) % time, four readings, two descent limits at that time
        Reference = ""
    end

    methods
        function obj=TelemetryPanel(app)
            obj.Labels=[app.AltitudeValue app.SpeedValue app.VerticalValue app.PressureValue];
            obj.NormalText=app.AltitudeValue.FontColor;
            palette=msp.palette();
            obj.Colors=[palette.primary;palette.warning;palette.error];
            hasDesign=(isobject(app) && isprop(app,'AltitudeHistoryAxes')) || ...
                (isstruct(app) && isfield(app,'AltitudeHistoryAxes'));
            if ~hasDesign
                % The standalone instruments can also be embedded in a caller's grid.
                obj.buildStandaloneTiles(app);
            else
                obj.Axes=[app.AltitudeHistoryAxes app.SpeedHistoryAxes app.VerticalHistoryAxes app.PressureHistoryAxes];
                obj.LimitLabels=[app.VerticalLimit1 app.VerticalLimit2;app.PressureLimit1 app.PressureLimit2];
            end
            for k=1:4
                ax=obj.Axes(k);
                % Ruler, toolbar and graphics objects depend on live axes handles.
                ax.SortMethod='childorder'; ax.LooseInset=[3 2 4 2]; ax.YAxis.Exponent=0;
                ax.Toolbar=[]; disableDefaultInteractivity(ax);
                obj.Fills(k)=patch(ax,nan,nan,palette.primary, ...
                    'FaceAlpha',.08,'EdgeColor','none','HitTest','off');
                if k>=3
                    for n=1:2
                        color=obj.Colors(n+1,:);
                        obj.Limits(k-2,n)=yline(ax,0,'--','Color',color,'Alpha',.8, ...
                            'Visible','off','LineWidth',.8);
                    end
                end
                numTraces=1+2*(k>=3);
                for n=1:numTraces
                    obj.Traces(k,n)=line(ax,nan,nan,'Color',obj.Colors(n,:),'LineWidth',1.6);
                end
                obj.Dots(k)=line(ax,0,nan,'Marker','o','MarkerSize',4, ...
                    'MarkerFaceColor',palette.primary,'MarkerEdgeColor','none','Clipping','off');
            end
        end

        function reset(obj)
            obj.Samples=zeros(0,7);
        end

        function update(obj,s)
            t=s.Telemetry; w=s.Reference.World;
            stable=isfinite(t.apoapsis) && t.periapsis>w.AtmosphereHeight;
            limits=[nan nan;35 45];
            values=[t.altitude/1000 t.surfaceSpeed t.verticalSpeed t.dynamicPressure/1000];
            levels=ones(1,4);
            if ~stable && s.State.phase=="flight"
                thrust=0;
                stage=s.State.stage;
                if stage<=2 && s.State.fuel(stage)>1e-9
                    engines=[s.Craft.Thrust1 s.Craft.Thrust2];
                    thrust=engines(stage);
                end
                % Reserve 25% of rated thrust and use surface gravity throughout braking.
                net=max(0,.75*thrust/t.mass-w.Mu/w.Radius^2);
                speed=sqrt(2*t.altitude*net);
                limits(1,:)=-speed*[.6 1];
                if t.verticalSpeed<0
                    levels(3)=1+sum(t.verticalSpeed<=limits(1,:));
                end
            end
            levels(4)=1+sum(values(4)>=limits(2,:));
            now=s.State.t;
            if obj.Reference~=s.Reference.Id || (~isempty(obj.Samples) && ...
                    (now<obj.Samples(end,1) || now-obj.Samples(end,1)>30))
                obj.reset();
            end
            obj.Reference=string(s.Reference.Id);
            history=obj.Samples;
            if ~isempty(history) && history(end,1)==now, history(end,:)=[]; end
            history(end+1,:)=[now values limits(1,:)];
            cutoff=now-30;
            first=find(history(:,1)<=cutoff,1,'last');
            if ~isempty(first), history=history(first:end,:); end
            obj.Samples=history;
            % Clip the oldest segment at the left edge, even under time warp.
            if history(1,1)<cutoff
                fraction=(cutoff-history(1,1))/(history(2,1)-history(1,1));
                history(1,:)=history(1,:)+fraction*(history(2,:)-history(1,:));
                history(1,1)=cutoff;
            end
            x=history(:,1)-now;
            formats={'%.2f','%.1f','%+.1f','%.2f'};
            for k=1:4
                y=history(:,k+1);
                bounds=[];
                if k>=3
                    bounds=limits(k-2,:);
                    if k==3, bounds(bounds==0)=nan; end
                    for n=1:2
                        obj.showLimit(k-2,n,bounds(n));
                    end
                end
                domain=[y;bounds(isfinite(bounds))'];
                pad=max(.01,.12*(max(domain)-min(domain)));
                extent=[min(domain)-pad max(domain)+pad];
                obj.Axes(k).YLim=extent;
                obj.Axes(k).YTick=linspace(extent(1),extent(2),3);
                set(obj.Fills(k),'XData',[x(1);x;x(end)],'YData',[extent(1);y;extent(1)]);
                if k<=2
                    set(obj.Traces(k,1),'XData',x,'YData',y);
                else
                    thresholds=limits(2,:);
                    if k==3, thresholds=history(:,6:7); end
                    obj.drawAlertTrace(k,x,y,thresholds);
                end
                color=obj.Colors(levels(k),:);
                set(obj.Dots(k),'YData',values(k),'MarkerFaceColor',color);
                if levels(k)==1, color=obj.NormalText; end
                set(obj.Labels(k),'Text',sprintf(formats{k},values(k)),'FontColor',color);
            end
        end
    end

    methods (Access=private)
        function buildStandaloneTiles(obj,app)
            % Use the now-empty camera control grid for the four instruments.
            grid=app.CameraGrid;
            grid.Layout.Row=1; grid.Layout.Column=1;
            grid.RowHeight={'1x','1x'}; grid.ColumnWidth={'1x','1x'};
            grid.Padding=[4 6 8 6]; grid.RowSpacing=12; grid.ColumnSpacing=22;
            captions=[app.AltitudeCaption app.SpeedCaption app.VerticalCaption app.PressureCaption];
            background=app.DeckGrid.BackgroundColor;
            captionColor=.78*obj.NormalText+.22*background;
            muted=.62*obj.NormalText+.38*background;
            names=["ALT","SURF VEL","VSPD","DYN PRES"];
            units=["km","m/s","m/s","kPa"];
            times=["−30 s","−15 s","NOW"];
            align=["left","center","right"];

            for k=1:4
                tile=uigridlayout(grid,[4 3],'RowHeight',{15,28,'1x',13}, ...
                    'ColumnWidth',{'1x','1x','1x'},'Padding',[0 0 0 0], ...
                    'ColumnSpacing',0,'RowSpacing',2);
                tile.Layout.Row=1+(k>2); tile.Layout.Column=1+mod(k-1,2);

                heading=uigridlayout(tile,[1 3],'ColumnWidth',{'1x','fit','fit'}, ...
                    'Padding',[0 0 0 0],'ColumnSpacing',6);
                heading.Layout.Row=1; heading.Layout.Column=[1 3];
                caption=captions(k);
                caption.Parent=heading; caption.Layout.Row=1; caption.Layout.Column=1;
                caption.Tooltip=caption.Text; caption.Text=names(k);
                caption.FontSize=12; caption.FontWeight='normal'; caption.FontColor=captionColor;

                reading=uigridlayout(tile,[1 2],'ColumnWidth',{'fit','1x'}, ...
                    'Padding',[0 0 0 0],'ColumnSpacing',5);
                reading.Layout.Row=2; reading.Layout.Column=[1 3];
                value=obj.Labels(k);
                value.Parent=reading; value.Layout.Row=1; value.Layout.Column=1;
                value.FontName='Helvetica'; value.FontSize=23; value.FontWeight='bold';
                value.VerticalAlignment='bottom'; value.Tooltip=caption.Tooltip;
                unit=uilabel(reading,'Text',units(k),'FontSize',12,'FontColor',captionColor, ...
                    'VerticalAlignment','bottom');
                unit.Layout.Row=1; unit.Layout.Column=2;

                ax=uiaxes(tile,'Color','none','Box','off','XLim',[-30 0], ...
                    'XTick',-30:7.5:0,'XTickLabel',{},'YTickLabel',{}, ...
                    'TickLength',[0 0],'XColor','none','YColor','none', ...
                    'XGrid','on','YGrid','on','GridColor',obj.NormalText,'GridAlpha',.10);
                ax.Layout.Row=3; ax.Layout.Column=[1 3];
                hold(ax,'on');
                obj.Axes(k)=ax;
                if k>=3
                    for n=1:2
                        limitLabel=uilabel(heading,'Text','','FontColor',obj.Colors(n+1,:),'FontSize',10, ...
                            'HorizontalAlignment','right','Visible','off');
                        limitLabel.Layout.Row=1; limitLabel.Layout.Column=n+1;
                        obj.LimitLabels(k-2,n)=limitLabel;
                    end
                end
                for n=1:3
                    tick=uilabel(tile,'Text',times(n),'HorizontalAlignment',align(n), ...
                        'FontSize',10,'FontColor',muted);
                    tick.Layout.Row=4; tick.Layout.Column=n;
                end
            end
            app.ReadoutGrid.RowHeight={'1x'}; app.ReadoutGrid.ColumnWidth={'1x'};
            app.ReadoutGrid.Padding=[0 0 0 0];
        end

        function drawAlertTrace(obj,k,x,y,thresholds)
            margin=y-thresholds;
            if k==3, margin=-margin; end
            % Split line segments at every crossing. A single telemetry interval
            % can cross both limits, and the descent limits can move during it.
            left=margin(1:end-1,:); right=margin(2:end,:);
            [segment,boundary]=find((left<0 & right>0) | (left>0 & right<0));
            if ~isempty(segment)
                idx=sub2ind(size(left),segment,boundary);
                f=left(idx)./(left(idx)-right(idx));
                f=f(:);
                crossX=x(segment)+f.*(x(segment+1)-x(segment));
                crossY=y(segment)+f.*(y(segment+1)-y(segment));
                crossMargin=left(segment,:)+f.*(right(segment,:)-left(segment,:));
                [x,order]=unique([x;crossX]);
                y=[y;crossY]; y=y(order);
                margin=[margin;crossMargin]; margin=margin(order,:);
            end
            severity=1+sum((margin(1:end-1,:)+margin(2:end,:))>=0,2);
            if k==3, severity(y(1:end-1)+y(2:end)>=0)=1; end
            for n=1:3
                starts=find(severity==n);
                xx=[x(starts) x(starts+1) nan(size(starts))]';
                yy=[y(starts) y(starts+1) nan(size(starts))]';
                set(obj.Traces(k,n),'XData',xx(:),'YData',yy(:));
            end
        end

        function showLimit(obj,row,n,value)
            guide=obj.Limits(row,n); label=obj.LimitLabels(row,n);
            if ~isfinite(value)
                guide.Visible='off'; label.Visible='off';
                return
            end
            guide.Value=value; guide.Visible='on';
            % A header key stays readable when two lines converge on a shallow chart.
            if abs(value)>=1000
                number=sprintf('%.1fk',value/1000);
            elseif abs(value)<10
                number=sprintf('%.2g',value);
            else
                number=sprintf('%.0f',value);
            end
            label.Text=['┄ ' strrep(number,'-','−')]; label.Visible='on';
        end
    end
end
