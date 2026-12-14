function definition = startupWorld(action,value)
%STARTUPWORLD One-shot construction argument for the serialized app shell.
% A pending definition is consumed once. start() clears it on every exit,
% including constructor failure; existing running apps never consult it.
persistent pending
if nargin==0, action='take'; end
definition=[];
switch string(action)
    case 'set'
        pending=value;
    case 'clear'
        pending=[];
    case 'take'
        if isempty(pending)
            definition=msp.WorldDefinition.loadStartup();
        else
            definition=pending; pending=[];
        end
    otherwise
        error('msp:StartupWorld','Unknown startup operation.');
end
end
