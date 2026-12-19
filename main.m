function main(parts, animate, useSimulink)
% main('E',true) replays a freshly simulated classical mission.

if nargin<1 || isempty(parts), parts='ABCDEFGHI'; end
if nargin<2, animate=false; end
if nargin<3, useSimulink=license('test','Simulink') && ~isempty(ver('simulink')); end

parts = upper(char(parts));
assert(all(ismember(parts,'ABCDEFGHI')), 'Invalid project part.');
root = fileparts(mfilename('fullpath'));
addpath(root,fullfile(root,'models'),fullfile(root,'controllers'),fullfile(root,'experiments'));
cfg = struct('root',root,'teamNumber',4,'animate',animate,'saveFigs',true,'dt',1e-3,'useSimulink',useSimulink,'outDir',fullfile(root,'results'));
if ~exist(cfg.outDir,'dir'), mkdir(cfg.outDir); end
assert(~isempty(ver('control')),'Control System Toolbox is required.');

P = teamParameters(cfg.teamNumber);
P99 = teamParameters(99);
assert(abs(P99.v0-8.0972)<5e-5,'Team 99 hover verification failed.');
fprintf('Team %d: hover voltage %.6f V; Team 99 check %.4f V\n',P.teamNumber,P.v0,P99.v0);

G = classicalGains(P);
C4 = [];

if contains(parts,'A'), runPartA(P,cfg); end
if contains(parts,'B'), runPartB(P,cfg); end
if contains(parts,'C'), C4 = runPartC(P,G,cfg); end
if contains(parts,'D'), runPartD(P,G,cfg,C4); end
if contains(parts,'E'), runPartE(P,G,cfg); end
if contains(parts,'F'), runPartF(P,cfg); end
if contains(parts,'G'), runPartG(P, G, cfg); end
if contains(parts,'H'), runPartH(P,G,cfg); end
if contains(parts,'I'), runPartI(P,G,cfg); end
fprintf('Finished Parts %s. Results: %s\n',parts,cfg.outDir);
end
