% Abstract class that defines an interface to implement robot kinetics.
%
% DQ_Kinetics Properties:
%   masses_ - Vector of doubles representing the masses of every rigid body in the kinematic chain.
%   number_of_bodies_ - Double representing the number of rigid bodies in the kinematic chain. This might be different from the size of the configuration vector (e.g., for UAVs).
%   position_CoM_ - Vector of pure quaternions representing the positions of the centers of mass of every rigid body in the kinematic chain.
%   reference_frame_CoM_ - Vector of unit dual quaternions representing the reference frames associated with the centers of mass of every rigid body in the kinematic chain.
%   inertia_tensors_ - Vector of 3x3 matrices representing the inertia tensors of every rigid body in the kinematic chain, expressed on their body reference frames.
%
% DQ_Kinetics Methods (Concrete, private):
%       DQ_Kinetics - Throw an error. You are not supposed to create objects from this class, but MATLAB has no equivalent to C++'s "= delete" for constructors.
%
% DQ_Kinetics Methods (Static, protected):
%       check_pure_quaternions_vector - Chek whether a vector has only pure quaternion elements.
%       check_unit_dual_quaternions_vector - Chek whether a vector has only unit dual quaternion elements.
%
% DQ_Kinetics Methods (Concrete, protected):
%       check_dimensions - Check whether the inertial parameters matches the number of rigid bodies in the kinematic chain.
%       check_dimensions_inertia_tensors - Check whether the intertia tensors are 3x3 matrices and the input vector matches the number of rigid bodies in the kinematic chain.
%
% DQ_Kinetics Methods (Concrete, public):
%       set_masses - Set the vector the masses of every rigid body in the kinematic chain.
%       get_masses - Get the vector the masses of every rigid body in the kinematic chain.
%       set_number_bodies - Set the number of rigid bodies in the kinematic chain.
%       get_number_bodies - Get the number of rigid bodies in the kinematic chain.
%       set_position_center_of_masses - Set the position of center of mass of every rigid body in the kinematic chain. By default, assigns to it a reference frame with unit rotation quaternion.
%       get_position_center_of_masses - Get the position of the center of mass of every rigid body in the kinematic chain.
%       set_references_of_center_of_masses - Set  the reference frame of the center of mass of every rigid body in the kinematic chain.
%       get_references_of_center_of_masses - Get the reference frame of the center of mass of every rigid body in the kinematic chain.
%       set_inertia_tensors - Set the vector of the inertia tensors of every rigid body in the kinematic chain. They must be expressed on their own CoM's reference frame.
%       get_inertia_tensors - Get the vector of the inertia tensors of every rigid body in the kinematic chain. They are expressed on their own CoM's reference frame.
%       set_inertial_parameters - Set the vectors of inertial parameters of every rigid body in the kinematic chain. Inertia tensors must be expressed on their own CoM's reference frame.
%       get_inertial_parameters - Get the vectors of inertial parameters of every rigid body in the kinematic chain. Inertia tensors are expressed on their own CoM's reference frame.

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
    properties (Access = private)
        masses_;
        number_of_bodies_;
        position_CoMs_;
        reference_frame_CoMs_;
        inertia_tensors_;
    end

    methods (Access = private)
        function obj = DQ_Kinetics()
            % DQ_KINEMATICS(): Throw an error. You are not supposed to
            % create objects from this class, but MATLAB has no equivalent
            % to C++'s "= delete" for constructors.
            error('DQ_Kinetics:NoConstructor', 'This class cannot be instantiated.');
        end
    end

    methods (Static = true, Access = protected)
        function check_unit_dual_quaternions_vector(inertial_parameters)
            % CHECK_UNIT_DUAL_QUATERNIONS_VECTOR(inertial_parameters):
            % cheks whether a vector has only unit dual quaternion elements.
            for i=1:size(inertial_parameters, 1)
                if(~is_unit(inertial_parameters(i,:)))
                    error(['Invalid input. Expected a vector of' ...
                       ' unit dual quaternions.'])
                end
            end
        end

        function check_pure_quaternions_vector(inertial_parameters)
            % CHECK_PURE_QUATERNIONS_VECTOR(inertial_parameters): cheks
            % whether a vector has only pure quaternion elements.
            for i=1:size(inertial_parameters, 1)
                if(~is_pure_quaternion(inertial_parameters(i,:)))
                    error(['Invalid input. Expected a vector of' ...
                       ' pure quaternions.'])
                end
            end
        end
    end

    methods (Access = protected)
        function check_dimensions(obj, inertial_parameters)
            % CHECK_DIMENSIONS(inertial_parameters) checks whether the
            % inertial parameters matches the number of rigid bodies in the
            % kinematic chain.
            if (isempty(obj.number_of_bodies_))
                error(['The kinematic chain has no rigid bodies.' ...
                       ' Make sure number_of_bodies_ has been' ...
                       ' initialized using set_number_bodies().'])
            end

            if (size(inertial_parameters, 1) ~= obj.number_of_bodies_)
                error(['Invalid dimensions. Expected one inertial' ...
                       ' parameter per rigid body in the chain.'])
            end
        end

        function check_dimensions_inertia_tensors(obj, inertia_tensors)
            % CHECK_DIMENSIONS_INERTIA_TENSORS(inertia_tensors) checks
            % whether the intertia tensors are 3x3 matrices and the input
            % vector matches the number of rigid bodies in the kinematic
            % chain.
            if (isempty(obj.number_of_bodies_))
                error(['The kinematic chain has no rigid bodies.' ...
                       ' Make sure number_of_bodies_ has been' ...
                       ' initialized using set_number_bodies().'])
            end

            if (~all([obj.number_of_bodies_, 3, 3] == size(inertia_tensors)))
                error(['Invalid inertia tensors. Expected one 3x3' ...
                       ' matrix per rigid body in the chain.'])
            end
        end
    end

    methods (Access = public)
        function set_masses(obj, masses)
            % SET_MASSES(mass) sets the vector the masses of every rigid
            % body in the kinematic chain.
            obj.check_dimensions(masses);
            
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
            obj.check_dimensions(position_CoMs);
            obj.check_pure_quaternions_vector(position_CoMs);

            obj.position_CoMs_ = position_CoMs;
            
            % Assings a default reference frame. This can be updated using
            % the set_references_of_center_of_masses()
            obj.reference_frame_CoMs_ = DQ();
            for i=1:obj.number_of_bodies_
                r = DQ(1);
                p = DQ(obj.position_CoMs_(i,:));
                x_cm_in_endlink = r + (1/2)*DQ.E*p*r;

                obj.reference_frame_CoMs_(i,:) = x_cm_in_endlink;
            end
        end

        function position_CoM = get_position_center_of_masses(obj)
            % GET_POSITION_CENTER_OF_MASSES() gets the position of the
            % center of mass of every rigid body in the kinematic chain.

            position_CoM = obj.position_CoMs_;
        end

        function set_references_of_center_of_masses(obj, reference_frame_CoMs)
            % SET_REFERENCES_OF_CENTER_MASSES(reference_frame_CoMs) sets
            % the reference frame of the center of mass of every rigid body
            % in the kinematic chain.
            obj.check_dimensions(reference_frame_CoMs);
            obj.check_unit_dual_quaternions_vector(reference_frame_CoMs);

            obj.reference_frame_CoMs_ = reference_frame_CoMs;

            % Update the CoM positions
            for i=1:obj.number_of_bodies_
                p = reference_frame_CoMs(i,:).translation;
                if (p ~= obj.position_CoMs_(i,:))
                    warning(['You changed the position of the CoM number' ...
                             ' %i. Make sure that this was intentional.'], ...
                             i);
                end
                obj.position_CoMs_(i,:) = p;
            end
        end

        function reference_frame_CoMs = get_references_of_center_of_masses(obj)
            % GET_REFERENCES_OF_CENTER_MASSES() gets the reference frame of
            % the center of mass of every rigid body in the kinematic
            % chain.
            reference_frame_CoMs = obj.reference_frame_CoMs_;
        end

        function set_inertia_tensors(obj,inertia_tensors)
            % SET_INERTIA_TENSORS(inertia_tensor) sets the vector of the
            % inertia tensors of every rigid body in the kinematic chain.
            % They must be expressed on their own CoM's reference frame.
            obj.check_dimensions_inertia_tensors(inertia_tensors);
            
            obj.inertia_tensors_ = inertia_tensors;
        end

        function inertia_tensors = get_inertia_tensors(obj)
            % GET_INERTIA_TENSORS() gets the vector of the inertia tensors
            % of every rigid body in the kinematic chain. They are
            % expressed on their own CoM's reference frame.
            
            inertia_tensors = obj.inertia_tensors_;
        end

        function set_inertial_parameters(obj, number_of_bodies, masses, inertia_tensors, position_CoMs, reference_frame_CoMs)
            % SET_INERTIAL_PARAMETERS(number_of_bodies, masses,
            % inertia_tensors, position_CoMs, reference_frame_CoMs) sets
            % the vectors of inertial parameters of every rigid body in the
            % kinematic chain. Inertia tensors must be expressed on their
            % own CoM's reference frame.

            obj.number_of_bodies_ = number_of_bodies;
            obj.set_masses(masses);
            obj.set_inertia_tensors(inertia_tensors);
            obj.set_position_center_of_masses(position_CoMs);

            if (nargin == 6)
                obj.set_references_of_center_of_masses(reference_frame_CoMs);
            end
        end

        function [number_of_bodies, masses, inertia_tensors, position_CoMs, reference_frame_CoMs] = get_inertial_parameters(obj)
            % GET_INERTIAL_PARAMETERS() gets the vectors of inertial
            % parameters of every rigid body in the kinematic chain.
            % Inertia tensors are expressed on their own CoM's reference
            % frame.

            number_of_bodies = obj.number_of_bodies_;
            masses = obj.masses_ ;
            inertia_tensors = obj.inertia_tensors_;
            position_CoMs = obj.position_CoMs_;
            reference_frame_CoMs = obj.reference_frame_CoMs_;
        end
    end
end