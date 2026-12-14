function app = start(worldFile)
%START Launch MSP with a world package, or use config/startup.json.
if nargin==0
    definition=msp.WorldDefinition.loadStartup();
else
    definition=msp.WorldDefinition.load(worldFile);
end
msp.startupWorld('set',definition);
cleanup=onCleanup(@()msp.startupWorld('clear'));
app=matlab_space_program();
clear cleanup;
end
