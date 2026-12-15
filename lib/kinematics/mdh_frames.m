function frames = mdh_frames(q, MDH, jointTypes)
% MDH_FRAMES  Frame transforms of a serial chain in Modified DH (Craig) form.
%   frames = mdh_frames(q, MDH, jointTypes)
%   Each link: T_{i-1,i} = Rx(alpha_{i-1}) * Tx(a_{i-1}) * Rz(theta_i) * Tz(d_i)
%   Inputs:
%     q           joint values, N-vector; rad for revolute, m for prismatic
%                 joints. Numeric or symbolic.
%     MDH         N x 4 table [alpha_{i-1} (rad), a_{i-1} (m), d_i (m),
%                 theta_offset_i (rad)]. Numeric or symbolic.
%     jointTypes  char vector of 'R' (revolute: theta_i = q_i + offset) and
%                 'P' (prismatic: d_i = d_i + q_i), one per row, any case.
%                 Default: all 'R'.
%   Output:
%     frames      4 x 4 x N; frames(:,:,i) = T_0i, translations in m
n = size(MDH, 1);
if nargin < 3
    jointTypes = repmat('R', 1, n);
end
jointTypes = upper(char(jointTypes));
q = q(:);
if numel(jointTypes) ~= n || ~all(ismember(jointTypes, 'RP'))
    error('mdh_frames:jointTypes', 'jointTypes needs one ''R'' or ''P'' per MDH row (%d rows).', n);
end
if numel(q) ~= n
    error('mdh_frames:q', 'q has %d values but the MDH table has %d rows.', numel(q), n);
end

if isa(q, 'sym') || isa(MDH, 'sym')
    T = sym(eye(4));
else
    T = eye(4);
end
frames = repmat(T, [1 1 n]);

for i = 1:n
    alpha = MDH(i, 1);
    a = MDH(i, 2);
    d = MDH(i, 3);
    theta = MDH(i, 4);
    if jointTypes(i) == 'P'
        d = d + q(i);
    else
        theta = theta + q(i);
    end
    ca = cos(alpha); sa = sin(alpha);
    ct = cos(theta); st = sin(theta);
    A = [ct, -st, 0, a;
         st * ca, ct * ca, -sa, -sa * d;
         st * sa, ct * sa, ca, ca * d;
         0, 0, 0, 1];
    T = T * A;
    frames(:, :, i) = T;
end
end
