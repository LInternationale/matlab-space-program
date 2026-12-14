classdef AIHelpAssistant < handle
    %AIHELPASSISTANT Context-aware local flight tutorial for MATLAB Space Program.

    properties (SetAccess=private)
        Guide
    end
    properties (Access = private)
        App
        AssistantWindow
        HelpTabs
        LessonsTab
        LessonList
        LessonText
        ReplayButton
        TopicButtons
        AnswerTitle
        SuggestionLabel
        ReplyArea
        QuestionField
        Session
    end

    methods
        function obj = AIHelpAssistant(app, session)
            obj.App = app;
            obj.Session = session;
            obj.Guide=msp.PageGuide(app,session);
        end

        function show(obj)
            if isempty(obj.AssistantWindow) || ~isgraphics(obj.AssistantWindow, 'figure')
                obj.buildUI();
            end
            obj.Guide.refresh();
            obj.HelpTabs.SelectedTab=obj.LessonsTab;
            if ~isempty(obj.Guide.Current)
                obj.LessonList.Value=char(obj.Guide.Pages(obj.Guide.Current).Id);
            end
            obj.readLesson();
            obj.updateSuggestion();
            obj.positionWindow();
            obj.AssistantWindow.Visible = 'on';
            figure(obj.AssistantWindow);
        end

        function refresh(obj)
            obj.Guide.refresh();
            if ~isempty(obj.AssistantWindow) && isgraphics(obj.AssistantWindow) && ...
                    strcmp(obj.AssistantWindow.Visible, 'on')
                obj.updateSuggestion(); obj.updateReplay();
            end
        end

        function delete(obj)
            delete(obj.Guide);
            if ~isempty(obj.AssistantWindow) && isgraphics(obj.AssistantWindow)
                delete(obj.AssistantWindow);
            end
        end
    end

    methods (Access = private)
        function suggestion = nextSuggestion(obj)
            tab = obj.App.SideTabs.SelectedTab;
            switch obj.Session.Screen
                case "assembly"
                    if strcmp(obj.App.LaunchButton.Enable, 'off')
                        suggestion = "到“装配 → 质量与预设”点击“应用火箭配置”，再前往发射台。";
                    elseif isequal(tab, obj.App.MissionTab)
                        suggestion = "在“质量与预设”调整参数后点击“应用火箭配置”，或在“零件装配”组装火箭。";
                    elseif isequal(tab, obj.Session.MissionPanel.Tab)
                        suggestion = "选择任务和目标天体，也可以保留自由飞行。准备好后前往发射台。";
                    elseif isequal(tab, obj.App.TrainingTab)
                        suggestion = "选择轨道练习或返回练习。载入后飞行暂停，按 P 继续。";
                    else
                        suggestion = "可保留默认设计，直接点击“前往发射台”。要调整火箭，请打开“装配”。";
                    end
                case "launchpad"
                    suggestion = "发射台就绪。选择姿态辅助，点击“点火起飞”或在主窗口按 Enter。";
                case "flight"
                    if string(obj.App.ViewDropDown.Value) == "orbit"
                        suggestion = "在轨道地图双击天体可聚焦。按 M 回到飞行视图。";
                    else
                        suggestion = string(obj.App.HintLabel.Text);
                    end
                case "debrief"
                    suggestion = "查看飞行报告，再选择“同设计再飞一次”或“返回装配间”。";
            end
        end

        function ask(obj, question)
            obj.updateSuggestion();
            lines = splitlines(string(obj.answerQuestion(question)));
            % The panel heading already names the topic.
            if numel(lines)>1 && endsWith(lines(1),"："), lines(1)=[]; end
            obj.AnswerTitle.Text = question;
            obj.ReplyArea.Value = lines;
            c=msp.palette();
            for button = obj.TopicButtons
                if strcmp(button.Text,question)
                    button.BackgroundColor=[.10 .26 .28]; button.FontColor=c.primary;
                else
                    button.BackgroundColor=[.12 .16 .20]; button.FontColor=[.83 .87 .90];
                end
            end
        end

        function buildUI(obj)
            c=msp.palette();
            ink=[.91 .94 .96]; base=[.065 .085 .11]; surface=[.10 .13 .16];
            obj.AssistantWindow=uifigure('Name','帮助 · 小航飞行手册','Visible','off', ...
                'Position',[100 100 680 490],'Tag','msp-tutorial','Color',base);
            obj.AssistantWindow.Theme='dark';
            hide=@(~,~)set(obj.AssistantWindow,'Visible','off');
            obj.AssistantWindow.CloseRequestFcn=hide;

            outer=uigridlayout(obj.AssistantWindow,[2 1],'RowHeight',{38,'1x'}, ...
                'Padding',[16 12 16 12],'RowSpacing',9,'BackgroundColor',base);
            header=uigridlayout(outer,[1 2],'Padding',[0 0 0 0], ...
                'ColumnWidth',{'1x',60},'RowHeight',{'1x'},'BackgroundColor',base);
            uilabel(header,'Text','帮助  /  飞行手册','FontSize',22, ...
                'FontWeight','bold','FontColor',ink);
            uibutton(header,'Text','收起','BackgroundColor',surface, ...
                'FontColor',ink,'ButtonPushedFcn',hide);
            obj.HelpTabs=uitabgroup(outer);
            obj.LessonsTab=uitab(obj.HelpTabs,'Title','页面教程');
            lessons=uigridlayout(obj.LessonsTab,[2 2],'ColumnWidth',{170,'1x'}, ...
                'RowHeight',{'1x',34},'Padding',[10 12 10 12],'BackgroundColor',base);
            items=obj.Guide.Pages;
            obj.LessonList=uilistbox(lessons,'Items',cellstr([items.Title]), ...
                'ItemsData',cellstr([items.Id]),'Tag','msp-help-pages', ...
                'ValueChangedFcn',@(~,~)obj.readLesson());
            obj.LessonList.Layout.Row=[1 2];
            obj.LessonText=uitextarea(lessons,'Editable','off','FontSize',15, ...
                'BackgroundColor',surface,'FontColor',ink,'Tag','msp-help-steps');
            obj.LessonText.Layout.Row=1; obj.LessonText.Layout.Column=2;
            obj.ReplayButton=uibutton(lessons,'Text','在主界面重看本页', ...
                'Tag','msp-guide-replay','ButtonPushedFcn',@(~,~)obj.replayLesson());
            obj.ReplayButton.Layout.Row=2; obj.ReplayButton.Layout.Column=2;

            faq=uitab(obj.HelpTabs,'Title','快捷问答');
            root=uigridlayout(faq,[3 2], ...
                'RowHeight',{54,'1x',36},'ColumnWidth',{110,'1x'}, ...
                'Padding',[10 10 10 10],'RowSpacing',9,'ColumnSpacing',12, ...
                'BackgroundColor',base);
            hint=uigridlayout(root,[1 2],'Padding',[12 6 12 6], ...
                'ColumnWidth',{70,'1x'},'RowHeight',{'1x'}, ...
                'ColumnSpacing',10,'BackgroundColor',[.08 .18 .20]);
            hint.Layout.Row=1; hint.Layout.Column=[1 2];
            uilabel(hint,'Text','当前建议','FontColor',c.primary,'FontWeight','bold');
            obj.SuggestionLabel=uilabel(hint,'Text','','FontSize',14,'FontColor',ink, ...
                'Tag','msp-tutorial-suggestion','WordWrap','on');

            topics=["下一步","怎么起飞","怎么入轨","怎么返回", ...
                "地图/机动","自动驾驶","存档/重开","常用按键"];
            nav=uigridlayout(root,[numel(topics) 1],'Padding',[0 0 0 0], ...
                'RowHeight',repmat({'1x'},1,numel(topics)), ...
                'RowSpacing',3,'BackgroundColor',base);
            nav.Layout.Row=2; nav.Layout.Column=1;
            obj.TopicButtons=gobjects(1,numel(topics));
            for k=1:numel(topics)
                obj.TopicButtons(k)=uibutton(nav,'Text',topics(k),'FontSize',12, ...
                    'ButtonPushedFcn',@(~,~)obj.ask(topics(k)));
            end
            page=uigridlayout(root,[2 1],'RowHeight',{26,'1x'}, ...
                'Padding',[12 10 12 10],'RowSpacing',8,'BackgroundColor',surface);
            page.Layout.Row=2; page.Layout.Column=2;
            obj.AnswerTitle=uilabel(page,'Text','','FontSize',17, ...
                'FontWeight','bold','FontColor',ink);
            obj.ReplyArea=uitextarea(page,'Editable','off','FontSize',14, ...
                'FontColor',ink,'BackgroundColor',surface);

            input=uigridlayout(root,[1 2],'ColumnWidth',{'1x',72}, ...
                'RowHeight',{'1x'},'Padding',[0 0 0 0],'BackgroundColor',base);
            input.Layout.Row=3; input.Layout.Column=[1 2];
            obj.QuestionField=uieditfield(input,'text','FontSize',14, ...
                'Placeholder','输入飞行问题，例如：地图上怎么添加节点？');
            uibutton(input,'Text','发送','FontWeight','bold','BackgroundColor',c.primary, ...
                'FontColor',c.onPrimary,'ButtonPushedFcn',@(~,~)obj.submitQuestion());
            obj.ask("怎么起飞");
        end

        function readLesson(obj)
            pages=obj.Guide.Pages;
            lesson=pages([pages.Id]==string(obj.LessonList.Value));
            steps=compose('%d. %s',(1:size(lesson.Steps,1))',lesson.Steps(:,1));
            obj.LessonText.Value=[lesson.Title; ""; join(steps,newline+string(newline))];
            obj.updateReplay();
        end

        function updateReplay(obj)
            index=obj.Guide.Current;
            current=~isempty(index) && obj.Guide.Pages(index).Id==string(obj.LessonList.Value);
            obj.ReplayButton.Enable=matlab.lang.OnOffSwitchState(current);
            if current, obj.ReplayButton.Text='在主界面重看本页';
            else, obj.ReplayButton.Text='进入对应页面后可重看引导'; end
        end

        function replayLesson(obj)
            obj.AssistantWindow.Visible='off';
            figure(obj.App.UIFigure);
            obj.Guide.replay();
        end

        function submitQuestion(obj)
            question = strtrim(string(obj.QuestionField.Value));
            if strlength(question) > 0
                obj.ask(question);
                obj.QuestionField.Value = '';
            end
        end

        function answer = answerQuestion(obj, question)
            q = lower(string(question));
            context = obj.nextSuggestion();

            if contains(q, "下一步") || contains(q, "接下来") || ...
                    contains(q, "做什么")
                answer = "先根据你当前的位置给建议：" + newline + ...
                    context + newline + newline + ...
                    "你也可以问“怎么起飞”“怎么入轨”“怎么返回”“地图与机动”或“存档”。";
            elseif contains(q, "自动驾驶") || contains(q, "自动") || ...
                    contains(q, "全自动")
                answer = strjoin({ ...
                    '自动驾驶：在任务页选择目标后，可以启动“全自动执行”。'; ...
                    '程序会使用同一套物理模型控制姿态、油门、分级和任务步骤。'; ...
                    '按 X 或姿态/油门等手动操作可接管；P 仍然用于暂停和继续。'}, newline);
            elseif contains(q, "起飞") || contains(q, "发射") || ...
                    contains(q, "点火")
                answer = strjoin({ ...
                    '起飞流程：'; ...
                    '1. 保留默认设计，或在“装配 → 质量与预设”调整并应用火箭配置。'; ...
                    '2. 前往发射台，选择姿态辅助“稳定”。'; ...
                    '3. 点击“点火起飞 Enter”，或在主窗口按 Enter。'; ...
                    '4. 起飞后观察高度、垂直速度和姿态，按 P 可暂停。'; ...
                    ''; ...
                    '作用：应用配置会把火箭参数真正装入飞行器；'; ...
                    '稳定辅助能降低新手起飞时翻滚的风险。'}, newline);
            elseif contains(q, "入轨")
                answer = strjoin({ ...
                    '入轨建议：'; ...
                    '1. 起飞后用“稳定”或“顺行”辅助。'; ...
                    '2. 查看分级队列。默认返回组合在一级耗尽后按 Space 分离，再按一次点燃二级。'; ...
                    '3. 观察近地点和远地点，把近地点抬到大气层上方。'; ...
                    '4. 也可以点击“自动入轨（油门 / 分级）”由程序辅助控制。'; ...
                    ''; ...
                    '注意：自动入轨仍受真实推力、质量和燃料限制。'}, newline);
            elseif contains(q, "返回") || contains(q, "回收") || ...
                    contains(q, "开伞")
                if ~msp.StackStages.hasCapsule(obj.Session.Model.Craft)
                    answer = "当前飞行器由着陆器控制。打开着陆模式，观察地表速度和制动余量。" + ...
                        newline + "选择地速反向，使用发动机减速；接地前保持支腿朝下。";
                    return;
                end
                answer = strjoin({ ...
                    '返回回收建议：'; ...
                    '1. 保留二级，选择“逆行”并点火，观察近地点降入大气后收油。'; ...
                    '2. 确认分级队列的下一项为分离返回舱后，按 Space 执行。'; ...
                    '3. 低空进入允许窗口后按 C 开伞。'; ...
                    '4. 观察地表速度、垂直速度和姿态，等待安全接地。'; ...
                    ''; ...
                    '如果开伞按钮是灰色，说明高度、空速或动压条件还不满足。'}, newline);
            elseif contains(q, "地图") || contains(q, "机动") || ...
                    contains(q, "节点") || contains(q, "轨道")
                answer = strjoin({ ...
                    '地图与机动：'; ...
                    '• 按 M 在飞行视图和轨道地图之间切换。'; ...
                    '• 在大气层外点击未来轨道，再选择“添加机动节点”。'; ...
                    '• 打开右侧“机动”页可输入时间和三向 Δv；执行节点的点火预报显示在底部轨道仪表。'; ...
                    '• 选择“机动”SAS 对准节点，再按 P 继续。'; ...
                    ''; ...
                    '地图只用于查看和规划，不会自动替你点火。'}, newline);
            elseif contains(q, "存档") || contains(q, "保存") || ...
                    contains(q, "恢复") || contains(q, "重开")
                answer = strjoin({ ...
                    '存档与重开：'; ...
                    '• F5 快速保存，F9 快速恢复；恢复后默认暂停。'; ...
                    '• “保存飞行”可另存为 MAT 文件。'; ...
                    '• “重新发射”保留当前设计重新开始。'; ...
                    '• 飞行中不能修改火箭，需先返回装配间。'}, newline);
            elseif contains(q, "按键") || contains(q, "操作") || ...
                    contains(q, "键盘")
                answer = strjoin({ ...
                    '常用按键：'; ...
                    'W/S 俯仰，A/D 偏航，Q/E 滚转；'; ...
                    'Shift/Control 调整油门，Z 满油门，X 归零；'; ...
                    'P 暂停/继续，Space 分级，C 开伞；'; ...
                    'M 切换地图，F5/F9 快速保存/恢复。'}, newline);
            else
                answer = "我暂时没找到完全匹配的固定答案。" + newline + ...
                    "当前建议：" + context + newline + newline + ...
                    "可以试试问我：“下一步”“怎么起飞”“怎么入轨”“怎么返回”“地图与机动”或“存档与重开”。";
            end
        end

        function updateSuggestion(obj)
            suggestion = obj.nextSuggestion();
            if ~strcmp(obj.SuggestionLabel.Text, suggestion)
                obj.SuggestionLabel.Text = suggestion;
            end
        end

        function positionWindow(obj)
            % Open the handbook below its header button on the same monitor.
            button=findall(obj.App.HeaderGrid,'Tag','msp-open-tutorial');
            anchor=getpixelposition(button,true);
            origin=obj.App.UIFigure.Position(1:2)+anchor(1:2);
            monitors=get(groot,'MonitorPositions');
            inside=all(origin>=monitors(:,1:2) & origin<monitors(:,1:2)+monitors(:,3:4),2);
            index=find(inside,1);
            if isempty(index), index=1; end
            screen=monitors(index,:);
            extent=min(obj.AssistantWindow.Position(3:4),screen(3:4));
            corner=[origin(1),origin(2)-extent(2)-6];
            corner=max(screen(1:2),min(corner,screen(1:2)+screen(3:4)-extent));
            obj.AssistantWindow.Position=[corner extent];
        end
    end
end
