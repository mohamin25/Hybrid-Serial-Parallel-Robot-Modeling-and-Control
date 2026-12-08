% ===================== Example usage =====================
P = [-102.8; 55.93; 266.66];
phi = deg2rad(0); theta = deg2rad(0); psi = deg2rad(0);
R = euler_xyz_to_R(phi, theta, psi);

b_pts = [ 42.46   108.23   80.79  -108.62   -123.11     0.52 ;
          117.72   -63.01  -95.6   -62.18  -22.13         125.19 ;
          6.15      6.2       6.18   6.19       6.17       6.21    ];

r_pts = [ 103.28   121.03   9.41       -33        -112.84         -88.17;
           70.58   31.85   -124.77      -120.78     54.2           88.93;
           -6.15    -6.2    -6.18        -6.19       -6.17        -6.21     ];

% ---- Actuator length limits (absolute length, same unit as pts; usually mm) ----
stroke_min = 285;
stroke_max = 285+180;

out = ik_stewart_lengths(P, R, r_pts, b_pts, stroke_min, stroke_max);

disp("@@@@@@@@@@@@@")
disp(out.L)
disp("@@@@@@@@@@@@@")
disp(out.msg)

% ===================== Functions =====================

function out = ik_stewart_lengths(P, R, r_pts, b_pts, stroke_min, stroke_max)
% IK of Stewart platform (leg lengths) based on:
%   Li_vec = P + R*ri - bi
%   Li = norm(Li_vec)
%
% Inputs:
%   P      : 3x1 position of moving platform origin in base frame
%   R      : 3x3 rotation matrix of moving platform wrt base frame
%   r_pts  : 3xN matrix, columns are ri joint points in moving frame
%   b_pts  : 3xN matrix, columns are bi joint points in base frame
%   stroke_min (optional): scalar or Nx1 minimum actuator length (absolute)
%   stroke_max (optional): scalar or Nx1 maximum actuator length (absolute)
%
% Outputs (struct out):
%   out.L      : Nx1 actuator lengths
%   out.Lvec   : 3xN actuator vectors (each column is Li_vec)
%   out.L2     : Nx1 squared lengths
%   out.isRealPositive : Nx1 logical, true if Li is real and > 0
%   out.inStroke       : Nx1 logical, true if within stroke limits (if provided)
%   out.ok             : true if all legs are real/positive and (if provided) in stroke
%   out.msg            : status message

    % ---- Basic checks ----
    if ~isequal(size(P), [3,1])
        error('P must be 3x1.');
    end
    if ~isequal(size(R), [3,3])
        error('R must be 3x3.');
    end
    if size(r_pts,1) ~= 3 || size(b_pts,1) ~= 3
        error('r_pts and b_pts must be 3xN.');
    end
    if size(r_pts,2) ~= size(b_pts,2)
        error('r_pts and b_pts must have same number of columns (same N).');
    end

    N = size(r_pts,2);

    % ---- Compute leg vectors and lengths ----
    Lvec = zeros(3,N);
    L    = zeros(N,1);
    L2   = zeros(N,1);

    for i = 1:N
        Li_vec = P + R*r_pts(:,i) - b_pts(:,i);
        Lvec(:,i) = Li_vec;
        L2(i) = Li_vec.' * Li_vec;
        % numerical safety:
        L(i)  = sqrt(max(0, L2(i)));
    end

    % ---- Validity: real & positive ----
    isRealPositive = isreal(L) & (L > 0);

    % ---- Stroke check (optional) ----
    inStroke = true(N,1);
    hasStroke = (nargin >= 5) && ~isempty(stroke_min) && ~isempty(stroke_max);

    if hasStroke
        if isscalar(stroke_min), stroke_min = repmat(stroke_min, N, 1); end
        if isscalar(stroke_max), stroke_max = repmat(stroke_max, N, 1); end
        if ~isequal(size(stroke_min), [N,1]) || ~isequal(size(stroke_max), [N,1])
            error('stroke_min and stroke_max must be scalar or Nx1.');
        end
        inStroke = (L >= stroke_min) & (L <= stroke_max);
    end

    ok = all(isRealPositive) && all(inStroke);

    % ---- Pack output ----
    out.L = L;
    out.Lvec = Lvec;
    out.L2 = L2;
    out.isRealPositive = isRealPositive;
    out.inStroke = inStroke;
    out.ok = ok;

    % ---- Message (FIXED: no string multiplication) ----
    if ok
        out.msg = "OK: all actuator lengths are real/positive.";
        if hasStroke
            out.msg = out.msg + " And within stroke limits.";
        end
    else
        if ~all(isRealPositive)
            out.msg = "Invalid: some actuator lengths are non-positive or non-real (check pose/workspace).";
        elseif hasStroke && ~all(inStroke)
            out.msg = "Invalid: some actuator lengths are outside stroke limits.";
        else
            out.msg = "Invalid pose.";
        end
    end
end


function R = euler_xyz_to_R(phi, theta, psi)
% Euler XYZ: R = Rx(phi) * Ry(theta) * Rz(psi)

    Rx = [1 0 0;
          0 cos(phi) -sin(phi);
          0 sin(phi)  cos(phi)];

    Ry = [ cos(theta) 0 sin(theta);
           0          1 0;
          -sin(theta) 0 cos(theta)];

    Rz = [cos(psi) -sin(psi) 0;
          sin(psi)  cos(psi) 0;
          0         0        1];

    R = Rx * Ry * Rz;
end
