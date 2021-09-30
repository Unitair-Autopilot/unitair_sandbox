classdef SO3tools
%% Operations between representations of SO3 / so3 (rotations).
%  These were made from scratch to handle symbolic variables.
%  All quaternions [w,i,j,k] are assumed to have unit norm.
%  All angles are assumed to be expressed on [-PI,PI].
%  Be careful substituting zero in symbolically (use EPS instead).

methods (Static)

    function R = orthm(q)
        % Converts the quaternion q (as [w,i,j,k]) into an orthonormal matrix R.
        % The quaternion is assumed to have unit norm.
        Q = 2 * q(:) * q(:).';
        R = [1.0-Q(3,3)-Q(4,4),     Q(2,3)-Q(4,1),     Q(2,4)+Q(3,1);...
                 Q(2,3)+Q(4,1), 1.0-Q(2,2)-Q(4,4),     Q(3,4)-Q(2,1);...
                 Q(2,4)-Q(3,1),     Q(3,4)+Q(2,1), 1.0-Q(2,2)-Q(3,3)];
    end

    function V = skewm(v)
        % Converts the 3-vector v into a skew-symmetric matrix V encoding the cross-product operator.
        V = [  0.0, -v(3),  v(2);...
              v(3),   0.0, -v(1);...
             -v(2),  v(1),   0.0];
    end

    function q = exp(v)
        % Converts the so3 element v into the SO3 element q as a unit-quaternion [w,i,j,k].
        % The so3 element is assumed to have a nonzero norm less than 2PI.
        a = sqrt(dot(v,v));  % 0 < a < 2PI
        q = [cos(a/2); (sin(a/2)/a)*v(:)]';
    end

    function v = log(q)
        % Inverse of exp.
        % The quaternion q (as [w,i,j,k]) is assumed to have unit norm.
        a = q(2:end);
        v = (2*acos(q(1)) / sqrt(dot(a,a))) * a;
    end

end
end
