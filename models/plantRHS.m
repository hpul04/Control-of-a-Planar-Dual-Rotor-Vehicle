function dz = plantRHS(z,v,P,d)

if numel(d)<3, d(3)=0; end
dz = NonlinearModel(z,v(1),v(2),d(1),d(2),d(3),P);
end
