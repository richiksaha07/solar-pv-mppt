% Standalone PV + boost converter with P&O MPPT
% Run this once. It creates solar_mppt.slx in the current folder.

clear; clc;
mdl = 'solar_mppt';

if exist('sps_lib','file') == 0
    error(['Specialized Power Systems not found. It needs Simscape Electrical, ' ...
           'R2025b or older. Your version is R%s.'], version('-release'));
end
load_system('simulink');
load_system('sps_lib');
if bdIsLoaded(mdl), close_system(mdl,0); end
new_system(mdl); open_system(mdl);

Ts = 5e-6;

%% power circuit
pv   = addSps(mdl,'PV Array','PV Array',[150 80 250 180]);
cin  = addSps(mdl,'Series RLC Branch','Cin',[320 110 360 180]);
L    = addSps(mdl,'Series RLC Branch','L',[430 40 500 80]);
sw   = addSps(mdl,'Mosfet','MOSFET',[560 110 610 170]);
D    = addSps(mdl,'Diode','Diode',[660 40 710 80]);
co   = addSps(mdl,'Series RLC Branch','Cout',[760 110 800 180]);
R    = addSps(mdl,'Series RLC Branch','Rload',[840 110 880 180]);
vm   = addSps(mdl,'Voltage Measurement','Vout meas',[930 120 970 160]);
addSps(mdl,'powergui','powergui',[40 20 120 50]);

set_param([mdl '/powergui'],'SimulationMode','Discrete','SampleTime','5e-6');
try
    set_param(pv,'ModuleName','1Soltech 1STH-215-P');
catch
    warning('Pick module 1Soltech 1STH-215-P in the PV Array block by hand.');
end
set_param(pv,'Nser','4','Npar','1');
set_param(cin,'BranchType','RC','Resistance','0.1','Capacitance','100e-6');
set_param(L,'BranchType','L','Inductance','8e-3');
set_param(co,'BranchType','C','Capacitance','470e-6');
set_param(R,'BranchType','R','Resistance','60');
% default diode snubber wastes a lot of power here, so make it negligible
try
    set_param(D,'Rs','1e5','Cs','inf');
    set_param(sw,'Rs','1e5','Cs','inf');
catch
    warning('Set snubber Rs=1e5, Cs=inf in Diode and MOSFET by hand.');
end

% turn the parallel branches upright
set_param(cin,'Orientation','down');
set_param(co,'Orientation','down');
set_param(R,'Orientation','down');
set_param(sw,'Orientation','down');

p = phys(pv); pos = p(1); neg = p(2);
wireP(mdl,pos,first(cin));  wireP(mdl,last(cin),neg);
wireP(mdl,pos,first(L));    wireP(mdl,last(L),first(sw));
wireP(mdl,first(sw),first(D));
wireP(mdl,last(sw),neg);
wireP(mdl,last(D),first(co)); wireP(mdl,last(co),neg);
wireP(mdl,last(D),first(R));  wireP(mdl,last(R),neg);
v = phys(vm);
wireP(mdl,last(D),v(1));      wireP(mdl,neg,v(2));

%% inputs
add_block('simulink/Sources/Step',[mdl '/Irradiance'],'Position',[40 80 80 110], ...
    'Time','0.7','Before','1000','After','700','SampleTime','5e-6');
add_block('simulink/Sources/Constant',[mdl '/Temperature'],'Position',[40 140 80 170], ...
    'Value','25');
add_line(mdl,'Irradiance/1','PV Array/1','autorouting','on');
add_line(mdl,'Temperature/1','PV Array/2','autorouting','on');

%% measurement and control
add_block('simulink/Signal Routing/Bus Selector',[mdl '/Bus Selector'], ...
    'Position',[150 280 160 360]);
add_line(mdl,'PV Array/1','Bus Selector/1','autorouting','on');
set_param([mdl '/Bus Selector'],'OutputSignals','V_PV,I_PV');

add_block('simulink/Discrete/Unit Delay',[mdl '/Delay V'],'Position',[230 280 265 310], ...
    'SampleTime','5e-6');
add_block('simulink/Discrete/Unit Delay',[mdl '/Delay I'],'Position',[230 330 265 360], ...
    'SampleTime','5e-6');
add_block('simulink/User-Defined Functions/MATLAB Function',[mdl '/MPPT_PO'], ...
    'Position',[330 290 430 350]);

code = strjoin({
'function Vref = po_mppt(Vpv, Ipv)'
'% Perturb and observe, updates every 20 ms'
'persistent vsum isum n Vold Pold ref'
'if isempty(n)'
'    vsum = 0; isum = 0; n = 0;'
'    Vold = 0; Pold = 0; ref = 100;'
'end'
''
'vsum = vsum + Vpv;'
'isum = isum + Ipv;'
'n = n + 1;'
''
'if n >= 4000              % 4000 x 5us = 20ms'
'    V = vsum/n;           % averaging removes switching ripple'
'    I = isum/n;'
'    P = V*I;'
'    dP = P - Pold;'
'    dV = V - Vold;'
'    step = 1;             % volts'
'    if dP ~= 0'
'        if (dP > 0) == (dV > 0)'
'            ref = ref + step;'
'        else'
'            ref = ref - step;'
'        end'
'    end'
'    ref = min(max(ref, 60), 140);'
'    Vold = V; Pold = P;'
'    vsum = 0; isum = 0; n = 0;'
'end'
'Vref = ref;'
}, newline);
chart = find(sfroot,'-isa','Stateflow.EMChart','Path',[mdl '/MPPT_PO']);
chart.Script = code;

add_block('simulink/Math Operations/Sum',[mdl '/Error'],'Position',[490 300 520 330], ...
    'Inputs','+-');
add_block('simulink/Discrete/Discrete PID Controller',[mdl '/PI'], ...
    'Position',[560 295 620 335]);
set_param([mdl '/PI'],'Controller','PI','P','0.002','I','1','SampleTime','5e-6', ...
    'LimitOutput','on','UpperSaturationLimit','0.9','LowerSaturationLimit','0', ...
    'AntiWindupMode','clamping');
add_block('simulink/Sources/Repeating Sequence',[mdl '/Sawtooth 5kHz'], ...
    'Position',[570 370 610 400],'rep_seq_t','[0 1/5000]','rep_seq_y','[0 1]');
add_block('simulink/Logic and Bit Operations/Relational Operator',[mdl '/PWM'], ...
    'Position',[670 310 700 350],'Operator','>');
add_block('simulink/Signal Attributes/Data Type Conversion',[mdl '/To double'], ...
    'Position',[730 315 780 345],'OutDataTypeStr','double');

add_line(mdl,'Bus Selector/1','Delay V/1','autorouting','on');
add_line(mdl,'Bus Selector/2','Delay I/1','autorouting','on');
add_line(mdl,'Delay V/1','MPPT_PO/1','autorouting','on');
add_line(mdl,'Delay I/1','MPPT_PO/2','autorouting','on');
add_line(mdl,'Delay V/1','Error/1','autorouting','on');
add_line(mdl,'MPPT_PO/1','Error/2','autorouting','on');
add_line(mdl,'Error/1','PI/1','autorouting','on');
add_line(mdl,'PI/1','PWM/1','autorouting','on');
add_line(mdl,'Sawtooth 5kHz/1','PWM/2','autorouting','on');
add_line(mdl,'PWM/1','To double/1','autorouting','on');
add_line(mdl,'To double/1','MOSFET/1','autorouting','on');

%% scopes
add_block('simulink/Math Operations/Product',[mdl '/P = V x I'],'Position',[330 420 360 450]);
add_block('simulink/Sinks/Scope',[mdl '/PPV'],'Position',[420 420 450 450]);
add_block('simulink/Sinks/Scope',[mdl '/Vout'],'Position',[1020 125 1050 155]);
add_line(mdl,'Bus Selector/1','P = V x I/1','autorouting','on');
add_line(mdl,'Bus Selector/2','P = V x I/2','autorouting','on');
add_line(mdl,'P = V x I/1','PPV/1','autorouting','on');
add_line(mdl,'Vout meas/1','Vout/1','autorouting','on');

set_param(mdl,'SolverType','Fixed-step','Solver','FixedStepDiscrete', ...
    'FixedStep','5e-6','StopTime','1.2');

save_system(mdl);
sim(mdl);
open_system([mdl '/PPV']);
open_system([mdl '/Vout']);
disp('Done. solar_mppt.slx is saved in this folder.');

%% helper functions
function path = addSps(mdl,libName,newName,pos)
    % library folders differ between releases, so search by block name
    blks = find_system('sps_lib','LookUnderMasks','all','FollowLinks','on','Type','block');
    names = strtrim(regexprep(get_param(blks,'Name'),'\s+',' '));
    hit = blks(strcmpi(names,libName));
    if isempty(hit), error('Block "%s" not found in sps_lib', libName); end
    [~,k] = min(cellfun(@length,hit));
    path = [mdl '/' newName];
    add_block(hit{k},path,'Position',pos);
end
function p = phys(blk)
    h = get_param(blk,'PortHandles');
    p = [h.LConn h.RConn];
end
function p = first(blk)
    q = phys(blk); p = q(1);
end
function p = last(blk)
    q = phys(blk); p = q(end);
end
function wireP(mdl,a,b)
    add_line(mdl,a,b,'autorouting','on');
end
