function system=loadTestSystem()
% Shared three-body fixture for scenarios involving LITH and VELA.
root=fileparts(fileparts(fileparts(mfilename('fullpath'))));
system=msp.WorldDefinition.load(fullfile(root,'worlds','test-system','world.json'));
end
