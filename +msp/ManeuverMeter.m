classdef ManeuverMeter < handle
    %MANEUVERMETER Compact native vertical display of maneuver completion.
    % The caller supplies residual-vector completion, not consumed fuel.
    properties (Access=private)
        Axes
        Fill
        Percentage
        Colors
        Bottom = .12
        Top = .88
    end

    methods
        function obj=ManeuverMeter(ax,designAxes)
            arguments
                ax (1,1) matlab.ui.control.UIAxes
                designAxes (1,1) logical = false
            end
            obj.Axes=ax;
            obj.Colors=msp.palette();
            cla(ax);
            if ~designAxes
                hold(ax,'on'); ax.Visible='off'; ax.Color='none'; ax.Box='off';
                ax.XLim=[0 1]; ax.YLim=[0 1]; ax.XDir='normal'; ax.YDir='normal';
                ax.XTick=[]; ax.YTick=[]; ax.ZTick=[];
            end
            ax.Toolbar=[]; disableDefaultInteractivity(ax);
            ax.LooseInset=[0 0 0 0];
            patch(ax,[.12 .88 .88 .12],[.10 .10 .90 .90], ...
                [.065 .085 .11],'EdgeColor',obj.Colors.border,'LineWidth',.75, ...
                'Tag','msp-dv-progress-frame','HitTest','off','PickableParts','none');
            obj.Fill=patch(ax,[.22 .78 .78 .22],repmat(obj.Bottom,1,4), ...
                obj.Colors.border,'EdgeColor','none','Tag','msp-dv-progress-fill', ...
                'HitTest','off','PickableParts','none');
            obj.Percentage=text(ax,.5,.96,'—','Color',[.78 .84 .88], ...
                'FontSize',8,'FontName','Menlo','HorizontalAlignment','center', ...
                'VerticalAlignment','middle','Interpreter','none', ...
                'Tag','msp-dv-progress-percent','HitTest','off','PickableParts','none');
            text(ax,.5,.035,'Δv','Color',[.62 .71 .77],'FontSize',8, ...
                'HorizontalAlignment','center','VerticalAlignment','middle', ...
                'Interpreter','none','HitTest','off','PickableParts','none');
        end

        function update(obj,fraction,active)
            if ~isgraphics(obj.Axes), return; end
            usable=isnumeric(fraction) && isreal(fraction) && isscalar(fraction) && isfinite(fraction);
            enabled=(islogical(active) || isnumeric(active)) && isreal(active) ...
                && isscalar(active) && isfinite(active) && logical(active);
            if usable && enabled
                fraction=max(0,min(1,double(fraction)));
                obj.Percentage.String=sprintf('%.0f%%',100*fraction);
                obj.Fill.FaceColor=obj.Colors.warning;
                if fraction>=1, obj.Fill.FaceColor=obj.Colors.primary; end
            else
                fraction=0;
                obj.Percentage.String='—';
                obj.Fill.FaceColor=obj.Colors.border;
            end
            level=obj.Bottom+(obj.Top-obj.Bottom)*fraction;
            obj.Fill.YData=[obj.Bottom obj.Bottom level level];
        end
    end
end
