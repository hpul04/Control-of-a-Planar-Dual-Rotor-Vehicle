function [S, out] = runSL(mdl, SP, T, dt)
    assignin('base', 'SP', SP);
    in  = Simulink.SimulationInput(mdl);
    in  = in.setVariable('SP', SP);
    in  = in.setModelParameter('StopTime', num2str(T), 'FixedStep', num2str(dt));
    out = sim(in);
    ls  = out.logsout;
    col = @(n) reshape(ls.getElement(n).Values.Data, [], 1);
    S.t = reshape(ls.getElement('x').Values.Time, [], 1);
    S.x = col('x');  S.y = col('y');  S.phi = col('phi');
    S.v = [col('v1') col('v2')];  S.vcmd = [col('v1_cmd') col('v2_cmd')];
    S.xref = col('x_ref');  S.yref = col('y_ref');
end
