classdef StagingPanel < handle
    %STAGINGPANEL Compact native staging stack: future above, next below.
    properties (SetAccess=private)
        AdvanceButton
    end
    properties (Access=private)
        Root
        CardsGrid
        Cards = gobjects(1,0)
        CardLabels = gobjects(1,0)
        DesignCardCount = 0
        ActiveCardCount = 0
        ReasonLabel
        Updating = false
        LastNextIndex = 0
        LastRows = []
    end

    methods
        function obj=StagingPanel(parentPanel,onAdvance,app)
            if nargin>=3
                obj.Root=app.StageStackGrid;
                obj.CardsGrid=app.StageCardsGrid;
                obj.AdvanceButton=app.StageAdvanceButton;
                obj.ReasonLabel=app.StageReason;
                obj.DesignCardCount=6;
                for k=1:obj.DesignCardCount
                    obj.Cards(k)=app.("StageCard"+k);
                    obj.CardLabels(k)=app.("StageCardLabel"+k);
                end
                obj.ActiveCardCount=obj.DesignCardCount;
                return
            end
            c=msp.palette();
            obj.Root=uigridlayout(parentPanel,[5 1]);
            obj.Root.Padding=[5 7 5 7]; obj.Root.RowSpacing=5;
            obj.Root.RowHeight={20,'1x',38,18,62};
            obj.Root.ColumnWidth={'1x'}; obj.Root.BackgroundColor=[.045 .065 .09];
            label=uilabel(obj.Root,'Text','分级队列','FontSize',12,'FontWeight','bold', ...
                'HorizontalAlignment','center','FontColor',c.primary);
            label.Layout.Row=1;
            obj.CardsGrid=uigridlayout(obj.Root,[6 1]);
            obj.CardsGrid.Layout.Row=2;
            obj.CardsGrid.Padding=[0 0 0 0]; obj.CardsGrid.RowSpacing=4;
            obj.CardsGrid.RowHeight=repmat({28},1,6); obj.CardsGrid.ColumnWidth={'1x'};
            obj.CardsGrid.Scrollable='on'; obj.CardsGrid.BackgroundColor=obj.Root.BackgroundColor;
            obj.ensureCards(6);
            obj.AdvanceButton=uibutton(obj.Root,'push','Text','下一级', ...
                'Tag','msp-stage-advance','FontSize',12,'FontWeight','bold', ...
                'BackgroundColor',c.primary,'FontColor',c.onPrimary, ...
                'ButtonPushedFcn',@(~,~)onAdvance());
            obj.AdvanceButton.Layout.Row=3;
            key=uilabel(obj.Root,'Text','Space 下一步','HorizontalAlignment','center', ...
                'FontSize',10,'FontColor',[.65 .72 .78]); key.Layout.Row=4;
            obj.ReasonLabel=uilabel(obj.Root,'Text','','WordWrap','on', ...
                'VerticalAlignment','top','FontSize',10,'FontColor',[.72 .78 .84], ...
                'Tag','msp-stage-reason'); obj.ReasonLabel.Layout.Row=5;
        end

        function launchAction(obj,label,available,reason)
            obj.AdvanceButton.Text=label;
            obj.AdvanceButton.Enable=matlab.lang.OnOffSwitchState(available);
            obj.AdvanceButton.Tooltip=reason; obj.ReasonLabel.Text=reason;
        end

        function update(obj,sequence)
            if obj.Updating, return; end
            obj.Updating=true;
            guard=onCleanup(@()obj.finishUpdate());
            c=msp.palette();
            if ~isequal(obj.LastRows,sequence.Rows)
                obj.updateCards(sequence.Rows,c);
                obj.LastRows=sequence.Rows;
            end
            obj.AdvanceButton.Enable=matlab.lang.OnOffSwitchState(sequence.CanAdvance);
            obj.AdvanceButton.Text=sequence.NextLabel;
            obj.AdvanceButton.Tooltip=sequence.Reason;
            obj.AdvanceButton.BackgroundColor=c.primary;
            if sequence.NextAction=="cutchute", obj.AdvanceButton.BackgroundColor=c.warning; end
            obj.ReasonLabel.Text=sequence.Reason;
            obj.ReasonLabel.FontColor=[.72 .78 .84];
            if sequence.NextAction=="cutchute", obj.ReasonLabel.FontColor=c.warning; end
            if obj.LastNextIndex~=sequence.NextIndex
                % Scroll only after a queue transition, not each telemetry
                % refresh: the player may scroll upward to inspect later
                % stages. scroll(container,component) is supported R2022b+.
                obj.LastNextIndex=sequence.NextIndex;
                % Do not synchronously wait for a web figure to finish
                % rendering during App Designer startup or queue rebuild.
                drawnow limitrate nocallbacks;
                if sequence.NextIndex>=1 && sequence.NextIndex<=obj.ActiveCardCount
                    scroll(obj.CardsGrid,obj.Cards(sequence.NextIndex));
                else
                    scroll(obj.CardsGrid,'bottom');
                end
            end
        end

        function delete(obj)
            if isempty(obj.Root) || ~isgraphics(obj.Root), return; end
            if obj.DesignCardCount==0
                delete(obj.Root);
            else
                extras=obj.Cards(obj.DesignCardCount+1:end);
                delete(extras(isgraphics(extras)));
            end
        end
    end

    methods (Access=private)
        function updateCards(obj,rows,c)
            count=numel(rows); obj.ensureCards(count); heights=cell(1,count);
            for k=1:count
                row=rows(k); card=obj.Cards(k); label=obj.CardLabels(k);
                background=[.075 .10 .13]; foreground=[.70 .76 .82]; height=28;
                suffix="";
                if row.State=="done"
                    background=[.055 .07 .09]; foreground=[.36 .43 .49]; height=18;
                    suffix=" ·";
                elseif row.State=="current"
                    background=[.07 .24 .27]; foreground=c.primary; height=38;
                    if row.Action=="cutchute"
                        background=[.28 .12 .075]; foreground=c.warning;
                    end
                end
                card.BackgroundColor=background;
                grid=label.Parent; grid.BackgroundColor=background;
                label.FontColor=foreground;
                label.Text=string(sprintf('%02d ',row.Number))+row.Name+suffix;
                label.Tooltip=row.Reason;
                heights{count+1-k}=height;
            end
            if count==0, heights={28}; end
            if ~isequal(obj.CardsGrid.RowHeight,heights), obj.CardsGrid.RowHeight=heights; end
        end

        function finishUpdate(obj)
            obj.Updating=false;
        end

        function ensureCards(obj,count)
            if obj.ActiveCardCount==count, return; end
            % Keep the design-time cards when a shorter sequence is loaded.
            retained=max(obj.DesignCardCount,count);
            excess=retained+1:numel(obj.Cards);
            delete(obj.Cards(excess));
            obj.Cards(excess)=[]; obj.CardLabels(excess)=[];
            for k=1:numel(obj.Cards)
                obj.Cards(k).Layout.Row=max(1,count+1-k);
                obj.Cards(k).Visible=matlab.lang.OnOffSwitchState(k<=count);
            end
            obj.CardsGrid.RowHeight=repmat({28},1,max(1,count));
            for k=numel(obj.Cards)+1:count
                card=uipanel(obj.CardsGrid,'Title','','BorderType','line', ...
                    'BackgroundColor',[.075 .10 .13],'Tag',sprintf('msp-stage-card-%d',k));
                card.Layout.Row=count+1-k;
                grid=uigridlayout(card,[1 1]);
                grid.Padding=[4 2 4 2]; grid.RowHeight={'1x'}; grid.ColumnWidth={'1x'};
                grid.BackgroundColor=card.BackgroundColor;
                obj.Cards(k)=card;
                obj.CardLabels(k)=uilabel(grid,'Text','', ...
                    'FontSize',11,'FontWeight','bold','WordWrap','on', ...
                    'HorizontalAlignment','center','FontColor',[.72 .78 .84]);
            end
            obj.ActiveCardCount=count;
            obj.LastNextIndex=0;
        end
    end
end
