% Abstract class that defines an interface to implement robot kinetics.
%
% DQ_Kinetics Properties:
%   masses_ - Vector of doubles representing the masses of every rigid body in the kinematic chain.
%   number_of_bodies_ - Double representing the number of rigid bodies in the kinematic chain. This might be different from the size of the configuration vector (e.g., for UAVs).
%   position_CoM_ - Vector of pure quaternions representing the positions of the centers of mass of every rigid body in the kinematic chain.
%   reference_frame_CoM_ - Vector of unit dual quaternions representing the reference frames associated with the centers of mass of every rigid body in the kinematic chain.
%   inertia_tensors_ - Vector of 3x3 matrices representing the inertia tensors of every rigid body in the kinematic chain, expressed on their body reference frames.
%
% DQ_Kinetics Methods (Concrete):
%       set_masses - Set the vector the masses of every rigid body in the kinematic chain.
%       get_masses - Get the vector the masses of every rigid body in the kinematic chain.
%       set_number_bodies - Set the number of rigid bodies in the kinematic chain.
%       get_number_bodies - Get the number of rigid bodies in the kinematic chain.
%       set_position_center_of_masses - Set

% (C) Copyright 2011-2026 DQ Robotics Developers
%
% This file is part of DQ Robotics.
%
%     DQ Robotics is free software: you can redistribute it and/or modify
%     it under the terms of the GNU Lesser General Public License as published 
%     by the Free Software Foundation, either version 3 of the License, or
%     (at your option) any later version.
%
%     DQ Robotics is distributed in the hope that it will be useful,
%     but WITHOUT ANY WARRANTY; without even the implied warranty of
%     MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
%     GNU Lesser General Public License for more details.
%
%     You should have received a copy of the GNU Lesser General Public License
%     along with DQ Robotics.  If not, see <http://www.gnu.org/licenses/>.
%
% DQ Robotics website: dqrobotics.github.io
%
% Contributors to this file:
%     1. Frederico Fernandes Afonso Silva (frederico.silva@manchester.ac.uk)
%          Class desing and original implementation.

classdef DQ_Kinetics < handle
    % DQ_Kinetics inherits the HANDLE superclass to avoid unnecessary
    % copies when passing DQ_Kinetics objects as arguments to methods.
    properties
        masses_;
        number_of_bodies_;
        position_CoM_;
        reference_frame_CoM_;
        inertia_tensors_;
    end

    methods
        function set_masses(obj, masses)
            % SET_MASSES(mass) sets the vector the masses of every rigid
            % body in the kinematic chain.
            
            obj.masses_ = masses;
        end

        function masses = get_masses(obj)
            % GET_MASSES() gets the vector of the masses of every rigid
            % body in the kinematic chain.
            
            masses = obj.masses_;
        end

        function set_number_bodies(obj, number_of_bodies)
            % SET_NUMBER_BODIES(number_of_bodies) sets the number of rigid
            % bodies in the kinematic chain.
            
            obj.number_of_bodies_ = number_of_bodies;
        end

        function ret = get_number_bodies(obj)
            % GET_NUMBER_BODIES() gets the number of rigid bodies in the
            % kinematic chain.

            ret = obj.number_of_bodies_;
        end

        function set_position_center_of_masses(obj, position_CoMs)
            % SET_POSITION_CENTER_OF_MASSES(position_CoMs) sets the
            % position of center of mass of every rigid body in the
            % kinematic chain. By default, assigns to it a reference frame
            % with unit rotation quaternion.

            obj.position_CoM_ = position_CoMs;
            
            % Assings a default reference frame. This can be updated using
            % the xxx
            obj.reference_frame_CoM_ = DQ();
            for i=1:size(obj.position_CoM_,1)
                r = DQ(1);

                p = DQ(obj.reference_frame_CoM_(i,:));
                if(~is_pure_quaternion(p))
                    formatSpec = 'obj.position_CoM_(i,:) of the %ith joint:\n';
                    fprintf(formatSpec,i);
                    display(p);
                    error('Error! The position of the center of mass should be a pure quaternion!');
                end

                x_cm_in_endlink = r + (1/2)*DQ.E*p*r;
                obj.reference_frame_CoM_(i,:) = x_cm_in_endlink;
                obj.reference_frame_CoM_(i,:) = x_cm_in_endlink;
            end
        end

        function position_CoM = get_position_center_of_masses(obj)
            % GET_POSITION_CENTER_OF_MASSES() gets the position of the
            % center of mass of every rigid body in the kinematic chain.

            position_CoM = obj.position_CoM_;
        end
    end
end