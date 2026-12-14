classdef PageGuide < handle
    %PAGEGUIDE Nonmodal first-visit lessons inside the running flight deck.
    properties (SetAccess=private)
        Pages
        Current = 1
    end
    properties (Access=private)
        App
        Session
        WorkshopTabs
        Context = strings(0,1)
        Seen = strings(0,1)
        VisitDir
        Banner
        Heading
        Instruction
        Acknowledge
        Edges
        Step = 0
        Target
        Trigger = ""
        StepClock
        PollClock
    end
    methods
        function obj=PageGuide(app,session)
            obj.App=app; obj.Session=session; obj.Pages=msp.tutorialPages();
            configTab=ancestor(app.ApplyCraftButton,'uitab');
            obj.WorkshopTabs=configTab.Parent;
            obj.VisitDir=getenv('MSP_TUTORIAL_DIR');
            if isempty(obj.VisitDir)
                obj.VisitDir=fullfile(fileparts(fileparts(mfilename('fullpath'))),'saves','tutorial-visits');
            end
            obj.Banner=app.GuideBanner;
            obj.Heading=app.GuideHeading;
            obj.Instruction=app.GuideInstruction;
            obj.Acknowledge=app.GuideAcknowledge;
            obj.Edges=[app.GuideEdge1 app.GuideEdge2 app.GuideEdge3 app.GuideEdge4];
        end

        function refresh(obj)
            a=obj.App; screen=string(obj.Session.Screen);
            tab=a.SideTabs.SelectedTab;
            if isequal(tab,a.MissionTab)
                if screen~="assembly"
                    side="workshopLocked";
                elseif isequal(obj.WorkshopTabs.SelectedTab,ancestor(a.ApplyCraftButton,'uitab'))
                    side="config";
                else
                    side="parts";
                end
            elseif isequal(tab,obj.Session.MissionPanel.Tab), side="missions";
            elseif isequal(tab,a.TrainingTab), side="management";
            elseif isequal(tab,a.LogTab), side="log";
            elseif isequal(tab,a.WorldTab), side="world";
            elseif isequal(tab,a.CraftTab), side=screen;
            elseif isequal(tab,obj.Session.PlannerPanel.Tab), side="nodes";
            elseif isequal(tab,obj.Session.TransferPanel.Tab), side="transfer";
            else, return;
            end
            view=string(a.ViewDropDown.Value);
            deck="orbitdeck"; if obj.Session.LandingMode, deck="landing"; end
            state=[screen;view;side;deck];
            old=obj.Context;
            if isequal(state,old), return; end
            obj.Context=state;
            if isempty(old) || screen~=old(1) || view~=old(2)
                id=screen;
                if view=="orbit" && screen~="debrief", id="map"; end
            elseif side~=old(3)
                id=side;
            else
                id=deck;
            end
            if id=="launchpad", id="pad"; end
            obj.dismiss();
            obj.Current=find([obj.Pages.Id]==id,1);
            if isempty(obj.Current), return; end
            marker=fullfile(obj.VisitDir,char(id));
            if ~any(obj.Seen==id) && ~isfolder(marker)
                obj.replay();
                % One marker per page lets parallel game instances record
                % independent visits without overwriting a shared list.
                obj.Seen(end+1)=id;
                [~,~]=mkdir(marker);
            end
        end

        function replay(obj)
            if isempty(obj.Current), return; end
            obj.Step=1; obj.Banner.Visible='on';
            obj.displayStep();
        end

        function poll(obj)
            if obj.Step==0 || (~isempty(obj.PollClock) && toc(obj.PollClock)<.22), return; end
            obj.PollClock=tic;
            if isempty(obj.Target) || ~isgraphics(obj.Target)
                obj.bindTarget();
            end
            obj.updatePrompt();
            obj.outline();
        end

        function performed(obj,event)
            if event=="skip"
                obj.dismiss();
            elseif obj.Step>0 && obj.Trigger==event
                obj.advance();
            end
        end

        function delete(obj)
            set(obj.Edges(isgraphics(obj.Edges)),'Visible','off');
            if isscalar(obj.Banner) && isgraphics(obj.Banner), obj.Banner.Visible='off'; end
        end
    end

    methods (Access=private)
        function advance(obj)
            if obj.Step==0, return; end
            if obj.Step==size(obj.Pages(obj.Current).Steps,1)
                obj.dismiss();
            else
                obj.Step=obj.Step+1; obj.displayStep();
            end
        end

        function dismiss(obj)
            if obj.Step==0, return; end
            obj.Step=0; obj.Target=[]; obj.Banner.Visible='off';
            set(obj.Edges,'Visible','off');
        end

        function displayStep(obj)
            lesson=obj.Pages(obj.Current); n=size(lesson.Steps,1);
            obj.Heading.Text=sprintf('%s   %d/%d',lesson.Title,obj.Step,n);
            obj.StepClock=tic; obj.PollClock=[];
            obj.Trigger="";
            obj.bindTarget(); obj.updatePrompt(); obj.outline();
        end

        function updatePrompt(obj)
            step=obj.Pages(obj.Current).Steps(obj.Step,:);
            trigger=step(3); instruction=step(1);
            h=obj.Target;
            if step(4)~="" && isscalar(h) && isgraphics(h) && ...
                    (strcmp(h.Enable,'off') || (isprop(h,'Items') && numel(h.Items)<2))
                trigger="read"; instruction=step(4);
            end
            if obj.Trigger==trigger, return; end
            obj.Trigger=trigger;
            obj.Instruction.Text=instruction; obj.Instruction.Tooltip=instruction;
            reading=trigger=="read";
            obj.Acknowledge.Visible=matlab.lang.OnOffSwitchState(reading);
            obj.Banner.ColumnWidth{2}=76*reading;
        end

        function bindTarget(obj)
            key=obj.Pages(obj.Current).Steps(obj.Step,2);
            if isprop(obj.App,key)
                obj.Target=obj.App.(key);
            else
                obj.Target=findall(obj.App.UIFigure,'Tag',key);
            end
        end

        function outline(obj)
            h=obj.Target;
            if ~isscalar(h) || ~isgraphics(h)
                set(obj.Edges,'Visible','off'); return;
            end
            node=h;
            while ~isequal(node,obj.App.UIFigure)
                if (isprop(node,'Visible') && strcmp(node.Visible,'off')) || ...
                        (isa(node,'matlab.ui.container.Tab') && ~isequal(node.Parent.SelectedTab,node))
                    set(obj.Edges,'Visible','off'); return;
                end
                node=node.Parent;
            end
            r=round(getpixelposition(h,true));
            if any(r(3:4)<3), set(obj.Edges,'Visible','off'); return; end
            x=r(1); y=r(2); w=r(3); ht=r(4); t=3;
            bounds=[x-t y-t w+2*t t; x-t y+ht w+2*t t; x-t y t ht; x+w y t ht];
            elapsed=toc(obj.StepClock);
            color=[1 .75 .32];
            if elapsed<3
                color=color*(.8+.2*cos(2*pi*elapsed/1.5));
            end
            for k=1:4
                edge=obj.Edges(k);
                if ~isequal(edge.Position,bounds(k,:)), edge.Position=bounds(k,:); end
                if ~isequal(edge.BackgroundColor,color), edge.BackgroundColor=color; end
                if strcmp(edge.Visible,'off'), edge.Visible='on'; end
            end
        end
    end
end
