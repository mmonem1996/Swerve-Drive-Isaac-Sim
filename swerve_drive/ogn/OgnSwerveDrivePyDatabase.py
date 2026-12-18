"""Support for simplified access to data on nodes of type swerve_drive.SwerveDrivePy

 __   ___ .  .  ___  __       ___  ___  __      __   __   __   ___
/ _` |__  |\ | |__  |__)  /\   |  |__  |  \    /  ` /  \ |  \ |__
\__| |___ | \| |___ |  \ /--\  |  |___ |__/    \__, \__/ |__/ |___

 __   __     .  .  __  ___     .  .  __   __     ___
|  \ /  \    |\ | /  \  |      |\/| /  \ |  \ | |__  \ /
|__/ \__/    | \| \__/  |      |  | \__/ |__/ | |     |

The description key value is required on all nodes and will be used in the generated documentation of the node. Visit https://docs.omniverse.nvidia.com/kit/docs/omni.graph.docs/latest/dev/ogn/ogn_reference_guide.html
for a detailed guide to the syntax of the .ogn file. Visit https://docs.omniverse.nvidia.com/kit/docs/omni.graph.docs/latest/dev/ogn/attribute_types.html
for more details about the supported attribute data types for inputs and outputs.
"""

import numpy
import sys
import traceback

import omni.graph.core as og
import omni.graph.core._omni_graph_core as _og
import omni.graph.tools.ogn as ogn



class OgnSwerveDrivePyDatabase(og.Database):
    """Helper class providing simplified access to data on nodes of type swerve_drive.SwerveDrivePy

    Class Members:
        node: Node being evaluated

    Attribute Value Properties:
        Inputs:
            inputs.angularGain
            inputs.execIn
            inputs.inputVelocity
            inputs.linearGain
            inputs.maxAngularSpeed
            inputs.maxLinearSpeed
            inputs.maxSteeringSpeed
            inputs.maxWheelSpeed
            inputs.optimizeSteeringAngles
            inputs.upAxis
            inputs.wheelBaseLength
            inputs.wheelBaseWidth
            inputs.wheelPositions
            inputs.wheelRadius
        Outputs:
            outputs.driveVelocityCommand
            outputs.steeringAngleCommand
    """

    # Imprint the generator and target ABI versions in the file for JIT generation
    GENERATOR_VERSION = (1, 79, 1)
    TARGET_VERSION = (2, 181, 8)

    # This is an internal object that provides per-class storage of a per-node data dictionary
    PER_NODE_DATA = {}

    # This is an internal object that describes unchanging attributes in a generic way
    # The values in this list are in no particular order, as a per-attribute tuple
    #     Name, Type, ExtendedTypeIndex, UiName, Description, Metadata,
    #     Is_Required, DefaultValue, Is_Deprecated, DeprecationMsg
    # You should not need to access any of this data directly, use the defined database interfaces
    INTERFACE = og.Database._get_interface([
        ('inputs:angularGain', 'double', 0, None, 'Angular velocity gain', {ogn.MetadataKeys.DEFAULT: '1.0'}, True, 1.0, False, ''),
        ('inputs:execIn', 'execution', 0, None, 'The input execution', {}, True, None, False, ''),
        ('inputs:inputVelocity', 'double3', 0, 'Velocity Commands for the vehicle', 'Velocity command: [vx (m/s), vy (m/s), omega (rad/s)]', {}, True, [0.0, 0.0, 0.0], False, ''),
        ('inputs:linearGain', 'double', 0, None, 'Linear velocity gain', {ogn.MetadataKeys.DEFAULT: '1.0'}, True, 1.0, False, ''),
        ('inputs:maxAngularSpeed', 'double', 0, None, 'Maximum angular rotation speed allowed for the vehicle in rad/s', {ogn.MetadataKeys.DEFAULT: '100000'}, False, 100000, False, ''),
        ('inputs:maxLinearSpeed', 'double', 0, None, 'Maximum linear speed allowed for the vehicle in m/s', {ogn.MetadataKeys.DEFAULT: '100000'}, False, 100000, False, ''),
        ('inputs:maxSteeringSpeed', 'double', 0, None, 'Maximum steering angular velocity in rad/s', {ogn.MetadataKeys.DEFAULT: '10.0'}, False, 10.0, False, ''),
        ('inputs:maxWheelSpeed', 'double', 0, None, 'Maximum rotation speed allowed for the drive wheels in rad/s', {ogn.MetadataKeys.DEFAULT: '100000'}, False, 100000, False, ''),
        ('inputs:optimizeSteeringAngles', 'bool', 0, None, 'Optimize steering angles to minimize rotation (flip wheel direction if needed)', {ogn.MetadataKeys.DEFAULT: 'true'}, True, True, False, ''),
        ('inputs:upAxis', 'double3', 0, None, 'The up axis of the vehicle', {ogn.MetadataKeys.DEFAULT: '[0.0, 0.0, 1.0]'}, True, [0.0, 0.0, 1.0], False, ''),
        ('inputs:wheelBaseLength', 'double', 0, None, 'Distance between front and rear axles in meters', {ogn.MetadataKeys.DEFAULT: '1.0'}, True, 1.0, False, ''),
        ('inputs:wheelBaseWidth', 'double', 0, None, 'Distance between left and right wheels in meters', {ogn.MetadataKeys.DEFAULT: '1.0'}, True, 1.0, False, ''),
        ('inputs:wheelPositions', 'double3[]', 0, None, 'Position of each wheel module with respect to chassis center of mass in meters [x, y, z]', {}, True, [], False, ''),
        ('inputs:wheelRadius', 'double[]', 0, None, 'An array of wheel radius in meters (one per wheel module)', {}, True, [], False, ''),
        ('outputs:driveVelocityCommand', 'double[]', 0, None, 'Drive velocity commands for the wheel joints in rad/s', {}, True, None, False, ''),
        ('outputs:steeringAngleCommand', 'double[]', 0, None, 'Steering angle commands for the steering joints in radians', {}, True, None, False, ''),
    ])

    @classmethod
    def _populate_role_data(cls):
        """Populate a role structure with the non-default roles on this node type"""
        role_data = super()._populate_role_data()
        role_data.inputs.execIn = og.AttributeRole.EXECUTION
        return role_data

    class ValuesForInputs(og.DynamicAttributeAccess):
        LOCAL_PROPERTY_NAMES = {"angularGain", "execIn", "inputVelocity", "linearGain", "maxAngularSpeed", "maxLinearSpeed", "maxSteeringSpeed", "maxWheelSpeed", "optimizeSteeringAngles", "upAxis", "wheelBaseLength", "wheelBaseWidth", "_setting_locked", "_batchedReadAttributes", "_batchedReadValues"}
        """Helper class that creates natural hierarchical access to input attributes"""
        def __init__(self, node: og.Node, attributes, dynamic_attributes: og.DynamicAttributeInterface):
            """Initialize simplified access for the attribute data"""
            context = node.get_graph().get_default_graph_context()
            super().__init__(context, node, attributes, dynamic_attributes)
            self._batchedReadAttributes = [self._attributes.angularGain, self._attributes.execIn, self._attributes.inputVelocity, self._attributes.linearGain, self._attributes.maxAngularSpeed, self._attributes.maxLinearSpeed, self._attributes.maxSteeringSpeed, self._attributes.maxWheelSpeed, self._attributes.optimizeSteeringAngles, self._attributes.upAxis, self._attributes.wheelBaseLength, self._attributes.wheelBaseWidth]
            self._batchedReadValues = [1.0, None, [0.0, 0.0, 0.0], 1.0, 100000, 100000, 10.0, 100000, True, [0.0, 0.0, 1.0], 1.0, 1.0]

        @property
        def wheelPositions(self):
            data_view = og.AttributeValueHelper(self._attributes.wheelPositions)
            return data_view.get()

        @wheelPositions.setter
        def wheelPositions(self, value):
            if self._setting_locked:
                raise og.ReadOnlyError(self._attributes.wheelPositions)
            data_view = og.AttributeValueHelper(self._attributes.wheelPositions)
            data_view.set(value)
            self.wheelPositions_size = data_view.get_array_size()

        @property
        def wheelRadius(self):
            data_view = og.AttributeValueHelper(self._attributes.wheelRadius)
            return data_view.get()

        @wheelRadius.setter
        def wheelRadius(self, value):
            if self._setting_locked:
                raise og.ReadOnlyError(self._attributes.wheelRadius)
            data_view = og.AttributeValueHelper(self._attributes.wheelRadius)
            data_view.set(value)
            self.wheelRadius_size = data_view.get_array_size()

        @property
        def angularGain(self):
            return self._batchedReadValues[0]

        @angularGain.setter
        def angularGain(self, value):
            self._batchedReadValues[0] = value

        @property
        def execIn(self):
            return self._batchedReadValues[1]

        @execIn.setter
        def execIn(self, value):
            self._batchedReadValues[1] = value

        @property
        def inputVelocity(self):
            return self._batchedReadValues[2]

        @inputVelocity.setter
        def inputVelocity(self, value):
            self._batchedReadValues[2] = value

        @property
        def linearGain(self):
            return self._batchedReadValues[3]

        @linearGain.setter
        def linearGain(self, value):
            self._batchedReadValues[3] = value

        @property
        def maxAngularSpeed(self):
            return self._batchedReadValues[4]

        @maxAngularSpeed.setter
        def maxAngularSpeed(self, value):
            self._batchedReadValues[4] = value

        @property
        def maxLinearSpeed(self):
            return self._batchedReadValues[5]

        @maxLinearSpeed.setter
        def maxLinearSpeed(self, value):
            self._batchedReadValues[5] = value

        @property
        def maxSteeringSpeed(self):
            return self._batchedReadValues[6]

        @maxSteeringSpeed.setter
        def maxSteeringSpeed(self, value):
            self._batchedReadValues[6] = value

        @property
        def maxWheelSpeed(self):
            return self._batchedReadValues[7]

        @maxWheelSpeed.setter
        def maxWheelSpeed(self, value):
            self._batchedReadValues[7] = value

        @property
        def optimizeSteeringAngles(self):
            return self._batchedReadValues[8]

        @optimizeSteeringAngles.setter
        def optimizeSteeringAngles(self, value):
            self._batchedReadValues[8] = value

        @property
        def upAxis(self):
            return self._batchedReadValues[9]

        @upAxis.setter
        def upAxis(self, value):
            self._batchedReadValues[9] = value

        @property
        def wheelBaseLength(self):
            return self._batchedReadValues[10]

        @wheelBaseLength.setter
        def wheelBaseLength(self, value):
            self._batchedReadValues[10] = value

        @property
        def wheelBaseWidth(self):
            return self._batchedReadValues[11]

        @wheelBaseWidth.setter
        def wheelBaseWidth(self, value):
            self._batchedReadValues[11] = value

        def __getattr__(self, item: str):
            if item in self.LOCAL_PROPERTY_NAMES:
                return object.__getattribute__(self, item)
            else:
                return super().__getattr__(item)

        def __setattr__(self, item: str, new_value):
            if item in self.LOCAL_PROPERTY_NAMES:
                object.__setattr__(self, item, new_value)
            else:
                super().__setattr__(item, new_value)

        def _prefetch(self):
            readAttributes = self._batchedReadAttributes
            newValues = _og._prefetch_input_attributes_data(readAttributes)
            if len(readAttributes) == len(newValues):
                self._batchedReadValues = newValues

    class ValuesForOutputs(og.DynamicAttributeAccess):
        LOCAL_PROPERTY_NAMES = { }
        """Helper class that creates natural hierarchical access to output attributes"""
        def __init__(self, node: og.Node, attributes, dynamic_attributes: og.DynamicAttributeInterface):
            """Initialize simplified access for the attribute data"""
            context = node.get_graph().get_default_graph_context()
            super().__init__(context, node, attributes, dynamic_attributes)
            self.driveVelocityCommand_size = None
            self.steeringAngleCommand_size = None
            self._batchedWriteValues = { }

        @property
        def driveVelocityCommand(self):
            data_view = og.AttributeValueHelper(self._attributes.driveVelocityCommand)
            return data_view.get(reserved_element_count=self.driveVelocityCommand_size)

        @driveVelocityCommand.setter
        def driveVelocityCommand(self, value):
            data_view = og.AttributeValueHelper(self._attributes.driveVelocityCommand)
            data_view.set(value)
            self.driveVelocityCommand_size = data_view.get_array_size()

        @property
        def steeringAngleCommand(self):
            data_view = og.AttributeValueHelper(self._attributes.steeringAngleCommand)
            return data_view.get(reserved_element_count=self.steeringAngleCommand_size)

        @steeringAngleCommand.setter
        def steeringAngleCommand(self, value):
            data_view = og.AttributeValueHelper(self._attributes.steeringAngleCommand)
            data_view.set(value)
            self.steeringAngleCommand_size = data_view.get_array_size()

        def _commit(self):
            _og._commit_output_attributes_data(self._batchedWriteValues)
            self._batchedWriteValues = { }

    class ValuesForState(og.DynamicAttributeAccess):
        """Helper class that creates natural hierarchical access to state attributes"""
        def __init__(self, node: og.Node, attributes, dynamic_attributes: og.DynamicAttributeInterface):
            """Initialize simplified access for the attribute data"""
            context = node.get_graph().get_default_graph_context()
            super().__init__(context, node, attributes, dynamic_attributes)

    def __init__(self, node):
        super().__init__(node)
        dynamic_attributes = self.dynamic_attribute_data(node, og.AttributePortType.ATTRIBUTE_PORT_TYPE_INPUT)
        self.inputs = OgnSwerveDrivePyDatabase.ValuesForInputs(node, self.attributes.inputs, dynamic_attributes)
        dynamic_attributes = self.dynamic_attribute_data(node, og.AttributePortType.ATTRIBUTE_PORT_TYPE_OUTPUT)
        self.outputs = OgnSwerveDrivePyDatabase.ValuesForOutputs(node, self.attributes.outputs, dynamic_attributes)
        dynamic_attributes = self.dynamic_attribute_data(node, og.AttributePortType.ATTRIBUTE_PORT_TYPE_STATE)
        self.state = OgnSwerveDrivePyDatabase.ValuesForState(node, self.attributes.state, dynamic_attributes)

    class abi:
        """Class defining the ABI interface for the node type"""

        @staticmethod
        def get_node_type():
            get_node_type_function = getattr(OgnSwerveDrivePyDatabase.NODE_TYPE_CLASS, 'get_node_type', None)
            if callable(get_node_type_function):  # pragma: no cover
                return get_node_type_function()
            return 'swerve_drive.SwerveDrivePy'

        @staticmethod
        def compute(context, node):
            def database_valid():
                return True
            try:
                per_node_data = OgnSwerveDrivePyDatabase.PER_NODE_DATA[node.node_id()]
                db = per_node_data.get('_db')
                if db is None:
                    db = OgnSwerveDrivePyDatabase(node)
                    per_node_data['_db'] = db
                if not database_valid():
                    per_node_data['_db'] = None
                    return False
            except:
                db = OgnSwerveDrivePyDatabase(node)

            try:
                compute_function = getattr(OgnSwerveDrivePyDatabase.NODE_TYPE_CLASS, 'compute', None)
                if callable(compute_function) and compute_function.__code__.co_argcount > 1:  # pragma: no cover
                    return compute_function(context, node)

                db.inputs._prefetch()
                db.inputs._setting_locked = True
                with og.in_compute():
                    return OgnSwerveDrivePyDatabase.NODE_TYPE_CLASS.compute(db)
            except Exception as error:  # pragma: no cover
                stack_trace = "".join(traceback.format_tb(sys.exc_info()[2].tb_next))
                db.log_error(f'Assertion raised in compute - {error}\n{stack_trace}', add_context=False)
            finally:
                db.inputs._setting_locked = False
                db.outputs._commit()
            return False

        @staticmethod
        def initialize(context, node):
            OgnSwerveDrivePyDatabase._initialize_per_node_data(node)
            initialize_function = getattr(OgnSwerveDrivePyDatabase.NODE_TYPE_CLASS, 'initialize', None)
            if callable(initialize_function):  # pragma: no cover
                initialize_function(context, node)

            per_node_data = OgnSwerveDrivePyDatabase.PER_NODE_DATA[node.node_id()]

            def on_connection_or_disconnection(*args):
                per_node_data['_db'] = None

            node.register_on_connected_callback(on_connection_or_disconnection)
            node.register_on_disconnected_callback(on_connection_or_disconnection)

        @staticmethod
        def initialize_nodes(context, nodes):
            for n in nodes:
                OgnSwerveDrivePyDatabase.abi.initialize(context, n)

        @staticmethod
        def release(node):
            release_function = getattr(OgnSwerveDrivePyDatabase.NODE_TYPE_CLASS, 'release', None)
            if callable(release_function):  # pragma: no cover
                release_function(node)
            OgnSwerveDrivePyDatabase._release_per_node_data(node)

        @staticmethod
        def init_instance(node, graph_instance_id):
            init_instance_function = getattr(OgnSwerveDrivePyDatabase.NODE_TYPE_CLASS, 'init_instance', None)
            if callable(init_instance_function):  # pragma: no cover
                init_instance_function(node, graph_instance_id)

        @staticmethod
        def release_instance(node, graph_instance_id):
            release_instance_function = getattr(OgnSwerveDrivePyDatabase.NODE_TYPE_CLASS, 'release_instance', None)
            if callable(release_instance_function):  # pragma: no cover
                release_instance_function(node, graph_instance_id)
            OgnSwerveDrivePyDatabase._release_per_node_instance_data(node, graph_instance_id)

        @staticmethod
        def update_node_version(context, node, old_version, new_version):
            update_node_version_function = getattr(OgnSwerveDrivePyDatabase.NODE_TYPE_CLASS, 'update_node_version', None)
            if callable(update_node_version_function):  # pragma: no cover
                return update_node_version_function(context, node, old_version, new_version)
            return False

        @staticmethod
        def initialize_type(node_type):
            initialize_type_function = getattr(OgnSwerveDrivePyDatabase.NODE_TYPE_CLASS, 'initialize_type', None)
            needs_initializing = True
            if callable(initialize_type_function):  # pragma: no cover
                needs_initializing = initialize_type_function(node_type)
            if needs_initializing:
                node_type.set_metadata(ogn.MetadataKeys.EXTENSION, "swerve_drive")
                node_type.set_metadata(ogn.MetadataKeys.UI_NAME, "OgnSwerveDrivePy")
                node_type.set_metadata(ogn.MetadataKeys.CATEGORIES, "extension:Category")
                node_type.set_metadata(ogn.MetadataKeys.DESCRIPTION, "The description key value is required on all nodes and will be used in the generated documentation of the node. Visit https://docs.omniverse.nvidia.com/kit/docs/omni.graph.docs/latest/dev/ogn/ogn_reference_guide.html for a detailed guide to the syntax of the .ogn file. Visit https://docs.omniverse.nvidia.com/kit/docs/omni.graph.docs/latest/dev/ogn/attribute_types.html for more details about the supported attribute data types for inputs and outputs.")
                node_type.set_metadata(ogn.MetadataKeys.LANGUAGE, "Python")
                OgnSwerveDrivePyDatabase.INTERFACE.add_to_node_type(node_type)

        @staticmethod
        def on_connection_type_resolve(node):
            on_connection_type_resolve_function = getattr(OgnSwerveDrivePyDatabase.NODE_TYPE_CLASS, 'on_connection_type_resolve', None)
            if callable(on_connection_type_resolve_function):  # pragma: no cover
                on_connection_type_resolve_function(node)

    NODE_TYPE_CLASS = None

    @staticmethod
    def register(node_type_class):
        OgnSwerveDrivePyDatabase.NODE_TYPE_CLASS = node_type_class
        og.register_node_type(OgnSwerveDrivePyDatabase.abi, 1)

    @staticmethod
    def deregister():
        og.deregister_node_type("swerve_drive.SwerveDrivePy")
