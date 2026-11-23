"""
    Class to control the environment in the modern gazebo simulator (gz sim), for example simple object manipulation.
    It has the same interface as the WorldController in gazebo_world_controller.py (gazebo-classic), but instead of
    the YARP worldInterface plugin it uses the gz-transport services of the gz sim world.

    Requirements:
        - python packages gz-transport-python and gz-msgs-python (conda-forge)
        - the world has to load the systems UserCommands and SceneBroadcaster
"""

import atexit
import math
import os
import threading
import time
import weakref

import numpy as np
from gz.msgs.boolean_pb2 import Boolean
from gz.msgs.empty_pb2 import Empty
from gz.msgs.entity_factory_pb2 import EntityFactory
from gz.msgs.entity_pb2 import Entity
from gz.msgs.pose_pb2 import Pose
from gz.msgs.pose_v_pb2 import Pose_V
from gz.msgs.scene_pb2 import Scene
from gz.msgs.stringmsg_v_pb2 import StringMsg_V
from gz.msgs.visual_pb2 import Visual
from gz.transport import Node

########################################################
# helper functions
########################################################


def _rpy_to_quat(rpy):
    """Convert roll, pitch, yaw in rad to a quaternion [w, x, y, z]."""
    cr, sr = math.cos(rpy[0] / 2), math.sin(rpy[0] / 2)
    cp, sp = math.cos(rpy[1] / 2), math.sin(rpy[1] / 2)
    cy, sy = math.cos(rpy[2] / 2), math.sin(rpy[2] / 2)
    return [cr * cp * cy + sr * sp * sy,
            sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy]


def _quat_to_rpy(q):
    """Convert a quaternion [w, x, y, z] to roll, pitch, yaw in rad."""
    w, x, y, z = q
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = math.asin(max(-1., min(1., 2 * (w * y - z * x))))
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return [roll, pitch, yaw]


def _make_pose_msg(location, orientation, name=""):
    """Create a gz.msgs.Pose from location [x, y, z] and orientation [roll, pitch, yaw] in rad."""
    msg = Pose(name=name)
    msg.position.x, msg.position.y, msg.position.z = (float(v) for v in location)
    q = _rpy_to_quat([float(v) for v in orientation])
    msg.orientation.w, msg.orientation.x, msg.orientation.y, msg.orientation.z = q
    return msg


def _fmt(values):
    return " ".join(str(float(v)) for v in values)


def _object_sdf(name, obj, size, location, orientation, color, gravity, collision, mass):
    """
        Create the SDF string for a simple object (box, sphere, cylinder, frame).
        The link, visual and collision get unique names derived from the model name, so they can be addressed later.
    """
    rgba = _fmt([c / 255. for c in color] + [1.])
    pose = _fmt(list(location) + list(orientation))

    if obj == "frame":
        # visual only: three thin cylinders for the x (red), y (green) and z (blue) axis
        length = 0.1 * float(size[0])
        radius = length / 20.
        axes = [("x", f"{length / 2} 0 0 0 1.5707963 0", "1 0 0 1"),
                ("y", f"0 {length / 2} 0 1.5707963 0 0", "0 1 0 1"),
                ("z", f"0 0 {length / 2} 0 0 0", "0 0 1 1")]
        visuals = "".join(
            f"<visual name='{name}_visual_{ax}'><pose>{ax_pose}</pose>"
            f"<geometry><cylinder><radius>{radius}</radius><length>{length}</length></cylinder></geometry>"
            f"<material><ambient>{ax_col}</ambient><diffuse>{ax_col}</diffuse></material></visual>"
            for ax, ax_pose, ax_col in axes)
        return (f"<sdf version='1.11'><model name='{name}'><static>true</static><pose>{pose}</pose>"
                f"<link name='{name}_link'>{visuals}</link></model></sdf>")

    if obj == "box":
        sx, sy, sz = (float(v) for v in size[:3])
        geometry = f"<box><size>{sx} {sy} {sz}</size></box>"
        inertia = [mass / 12. * (sy**2 + sz**2), mass / 12. * (sx**2 + sz**2), mass / 12. * (sx**2 + sy**2)]
    elif obj == "sphere":
        r = float(size[0])
        geometry = f"<sphere><radius>{r}</radius></sphere>"
        inertia = [2. / 5. * mass * r**2] * 3
    else:  # cylinder
        r, length = float(size[0]), float(size[1])
        geometry = f"<cylinder><radius>{r}</radius><length>{length}</length></cylinder>"
        ixx = mass / 12. * (3 * r**2 + length**2)
        inertia = [ixx, ixx, mass / 2. * r**2]

    collision_sdf = f"<collision name='{name}_collision'><geometry>{geometry}</geometry></collision>" if collision else ""
    return (f"<sdf version='1.11'><model name='{name}'><pose>{pose}</pose>"
            f"<link name='{name}_link'><gravity>{'true' if gravity else 'false'}</gravity>"
            f"<inertial><mass>{mass}</mass><inertia><ixx>{inertia[0]}</ixx><iyy>{inertia[1]}</iyy><izz>{inertia[2]}</izz>"
            f"<ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia></inertial>"
            f"{collision_sdf}"
            f"<visual name='{name}_visual'><geometry>{geometry}</geometry>"
            f"<material><ambient>{rgba}</ambient><diffuse>{rgba}</diffuse></material></visual>"
            f"</link></model></sdf>")

########################################################


class WorldController:
    """Class for controlling the gz sim world via gz-transport."""

    def __init__(self, world_name=None, timeout=5000, wait_for_world=30.):
        """
            Parameters:
                world_name      -- name of the gz sim world; None -> the first world of the running simulator is used
                timeout         -- timeout for a single service request in ms
                wait_for_world  -- time in s to wait for the simulator, if it is not running yet
        """
        self._timeout = timeout
        self._node = Node()
        self._objects = {}      # name -> description of the objects created by this controller
        self._counter = 0
        self._closed = False

        end = time.time() + wait_for_world
        if world_name is None:
            world_name = self._find_world(wait_for_world)
        self._world = "/world/" + world_name

        # the world services are available some time after the world itself (while the simulator is starting)
        while (self._world + "/create/blocking" not in self._node.service_list()
               or not self._node.request(self._world + "/scene/info", Empty(), Empty, Scene, 1000)[0]):
            if time.time() > end:
                raise RuntimeError(f"The services of the world '{world_name}' are not available. "
                                   "Does the world load the UserCommands system?")
            time.sleep(0.5)

        # delete the created objects at the latest when the interpreter shuts down
        # (weak reference, so that 'del controller' still cleans up immediately)
        self_ref = weakref.ref(self)

        def _cleanup():
            ctrl = self_ref()
            if ctrl is not None:
                ctrl.close()
        self._atexit_cleanup = _cleanup
        atexit.register(_cleanup)

    ########################################################
    # internal helpers
    def _find_world(self, wait):
        """Return the name of the first world of the running simulator."""
        end = time.time() + wait
        while True:
            ok, rep = self._node.request("/gazebo/worlds", Empty(), Empty, StringMsg_V, 1000)
            if ok and len(rep.data) > 0:
                return rep.data[0]
            if time.time() > end:
                raise RuntimeError("No gz sim world found. Is the simulator running?")
            time.sleep(0.5)

    def _request(self, service, msg, msg_type, rep_type=Boolean):
        """Send a request to a world service; returns (transport ok, reply)."""
        return self._node.request(self._world + "/" + service, msg, msg_type, rep_type, self._timeout)

    def _current_pose(self, entity_id, wait=0.5):
        """
            Return the current pose (position, quaternion [w, x, y, z]) of an entity from the topic pose/info; None if
            no message arrives.
            The topic is subscribed only during this call: while a subscription is active, the gz python bindings
            receive no service replies anymore (the request holds the GIL, the subscription callback waits for it).
        """
        topic = self._world + "/pose/info"
        received = threading.Event()
        result = {}

        def callback(msg):
            if received.is_set():
                return
            for p in msg.pose:
                if p.id == entity_id:
                    result["pose"] = ([p.position.x, p.position.y, p.position.z],
                                      [p.orientation.w, p.orientation.x, p.orientation.y, p.orientation.z])
                    received.set()

        self._node.subscribe(Pose_V, topic, callback)
        try:
            received.wait(wait)
        finally:
            self._node.unsubscribe(topic)
        return result.get("pose")

    def _scene_models(self):
        """Return the models of the world as dict name -> (id, pose message); None on failure."""
        ok, scene = self._request("scene/info", Empty(), Empty, Scene)
        if not ok:
            return None
        return {m.name: (m.id, m.pose) for m in scene.model}

    def _unique_name(self, base):
        """Create a model name, which does not exist yet in the world."""
        existing = self._scene_models() or {}
        while True:
            self._counter += 1
            name = f"{base}_{self._counter}"
            if name not in existing and name not in self._objects:
                return name

    def _spawn(self, req, name):
        """Create an entity and wait until the model is part of the scene (the reply of create comes earlier)."""
        ok, rep = self._request("create/blocking", req, EntityFactory)
        end = time.time() + (self._timeout / 1000. if ok and rep.data else 0.)
        while True:
            if name in (self._scene_models() or {}):
                return True
            if time.time() > end:
                return False
            time.sleep(0.02)

    def _remove(self, name):
        """Remove a model and wait until it is no longer part of the scene (the reply of remove comes earlier)."""
        ok, rep = self._request("remove/blocking", Entity(name=name, type=Entity.MODEL), Entity)
        if not (ok and rep.data):
            return False
        end = time.time() + self._timeout / 1000.
        while name in (self._scene_models() or {}):
            if time.time() > end:
                return False
            time.sleep(0.02)
        return True

    def _respawn_object(self, obj_id):
        """Recreate a simple object at its current pose with the stored (changed) properties."""
        pose = self.get_pose(obj_id)
        if pose is None:
            return False
        desc = self._objects[obj_id]
        if not self._remove(obj_id):
            return False
        sdf = _object_sdf(obj_id, desc["obj"], desc["size"], pose[:3], pose[3:], desc["color"],
                          desc["gravity"], desc["collision"], desc["mass"])
        return self._spawn(EntityFactory(sdf=sdf), obj_id)

    def del_all(self):
        """Delete all objects and models, which were created by this controller (the iCub stays in the world)."""
        result = True
        for name in list(self._objects):
            result = self.del_object(name) and result
        return result

########################################################
# object creation and manipulation
########################################################

    ########################################################
    # create object inside the simulator
    def create_object(self, obj, size, location, orientation, color, gravity=False, collision=True, mass=0.1):
        """
            Create an object of a specified type, size, location, orientation and color.

            Parameters:
                obj         -- object type string: 'sphere', 'box', 'cylinder', 'frame'.
                size        -- list of values specifying the size of an object. Parameters depend on object type:
                                box: [ x, y, z ]
                                sphere: [ radius ]
                                cylinder: [ radius, length ]
                                frame: [ scale ]
                location    -- coordinates of the object location, [ x, y, z ]
                orientation -- object rotation in rad, [ roll, pitch, yaw ]
                color       -- object color in RGB (values: [0...255]), [ r, g, b ]; ignored for frames
                gravity     -- object is affected by gravity (as in the gazebo-classic worldInterface default: False)
                collision   -- object collides with other objects
                mass        -- object mass in kg

            Returns:
                object name as string; returns "" at error
        """
        if obj not in ("sphere", "box", "cylinder", "frame"):
            print("Error: No correct object identifier given!")
            return ""

        name = self._unique_name(obj)
        if obj == "frame":
            gravity, collision = False, False
        sdf = _object_sdf(name, obj, size, location, orientation, color, gravity, collision, mass)
        if not self._spawn(EntityFactory(sdf=sdf), name):
            print("Error: Object creation failed!")
            return ""

        self._objects[name] = {"type": "object", "obj": obj, "size": list(size), "color": list(color),
                               "gravity": gravity, "collision": collision, "mass": mass}
        return name

    ########################################################
    # load 3D model into the simulator
    def create_model(self, filename, location, orientation):
        """
            Import a model from a sdf file.

            Parameters:
                filename    -- path to the sdf file or a model URI, e.g. 'model://car' (searched in GZ_SIM_RESOURCE_PATH)
                location    -- coordinates of the object location, [ x, y, z ]
                orientation -- object rotation in rad, [ roll, pitch, yaw ]

            Returns:
                string as internal model ID to reference the model. In case of an error an empty string is returned
        """
        if "://" not in filename:
            filename = os.path.abspath(filename)
        base = os.path.splitext(os.path.basename(filename.rstrip("/")))[0] or "model"
        name = self._unique_name(base)

        req = EntityFactory(sdf_filename=filename, name=name, allow_renaming=False)
        req.pose.CopyFrom(_make_pose_msg(location, orientation))
        if not self._spawn(req, name):
            print("Error: Model creation failed!")
            return ""

        self._objects[name] = {"type": "model", "file": filename}
        return name

    ########################################################
    # set object pose inside the simulator
    def set_pose(self, obj_id, location, rotation):
        """
            Set a new pose (location and rotation) for the given object.

            Parameters:
                obj_id      -- name of the object/model, e.g. returned by create_object
                location    -- coordinates of the object location, [ x, y, z ]
                rotation    -- object rotation in rad, [ roll, pitch, yaw ]

            Returns:
                True/False dependent on success/failure.
        """
        # the reply of set_pose does not indicate success, so check the existence of the model first
        if obj_id not in self._objects and obj_id not in (self._scene_models() or {}):
            print(f"Error: Object '{obj_id}' not found!")
            return False
        ok, _ = self._request("set_pose/blocking", _make_pose_msg(location, rotation, obj_id), Pose)
        return ok

    ########################################################
    # get object pose inside the simulator
    def get_pose(self, obj_id):
        """
            Obtain the object pose from the simulator.

            Parameters:
                obj_id      -- name of the object/model

            Returns:
                object pose [x, y, z, roll, pitch, yaw]; None on failure.
        """
        models = self._scene_models()
        if models is None or obj_id not in models:
            return None
        entity_id, scene_pose = models[obj_id]

        pose = self._current_pose(entity_id)
        if pose is not None:
            position, quat = pose
            return np.array(position + _quat_to_rpy(quat))

        # no pose messages (e.g. paused simulation) -> pose from the scene (can be outdated)
        p, o = scene_pose.position, scene_pose.orientation
        return np.array([p.x, p.y, p.z] + _quat_to_rpy([o.w, o.x, o.y, o.z]))

    ########################################################
    # set object name inside the simulator
    def set_name(self, obj_id, new_name):
        """
            !!! not supported by gz sim !!!
            Models can not be renamed in gz sim.

            Returns:
                (False, new_name)
        """
        print("Error: Renaming of models is not supported in gz sim!")
        return False, new_name

    ########################################################
    # change object color inside the simulator
    def change_color(self, obj_id, new_color):
        """
            Set a new color for the given object (only for objects created with create_object).

            Parameters:
                obj_id      -- name of the object
                new_color   -- object color in RGB (values: [0...255]), [ r, g, b ]

            Returns:
                True/False dependent on success/failure.
        """
        desc = self._objects.get(obj_id)
        if desc is None or desc["type"] != "object" or desc["obj"] == "frame":
            print("Error: Color can only be changed for objects created with create_object!")
            return False

        msg = Visual(name=obj_id + "_visual", parent_name=obj_id + "_link")
        for col in (msg.material.ambient, msg.material.diffuse):
            col.r, col.g, col.b = (c / 255. for c in new_color)
            col.a = 1.
        ok, rep = self._request("visual_config/blocking", msg, Visual)
        if ok and rep.data:
            desc["color"] = list(new_color)
            return True
        return False

    ########################################################
    # enable gravity for the given object
    def enable_gravity(self, obj_id, enable):
        """
            Enable gravity for the given object (only for objects created with create_object).
            gz sim cannot change this at runtime, so the object is recreated at its current pose.

            Parameters:
                obj_id      -- name of the object
                enable      -- Integer -> >0 enable gravity; <=0 disable gravity

            Returns:
                True/False dependent on success/failure.
        """
        desc = self._objects.get(obj_id)
        if desc is None or desc["type"] != "object" or desc["obj"] == "frame":
            print("Error: Gravity can only be changed for objects created with create_object!")
            return False
        desc["gravity"] = enable > 0
        return self._respawn_object(obj_id)

    ########################################################
    # enable collision for the given object
    def enable_collision(self, obj_id, enable):
        """
            Enable collision for the given object (only for objects created with create_object).
            gz sim cannot change this at runtime, so the object is recreated at its current pose.

            Parameters:
                obj_id      -- name of the object
                enable      -- Integer -> >0 enable collision; <=0 disable collision

            Returns:
                True/False dependent on success/failure.
        """
        desc = self._objects.get(obj_id)
        if desc is None or desc["type"] != "object" or desc["obj"] == "frame":
            print("Error: Collision can only be changed for objects created with create_object!")
            return False
        desc["collision"] = enable > 0
        return self._respawn_object(obj_id)

    ########################################################
    # get list with object names
    def get_list(self):
        """
            Return a list with the names of all models in the world (including the iCub and the ground plane).

            Returns:
                list with strings of object names; None on failure.
        """
        models = self._scene_models()
        return None if models is None else list(models)

    ########################################################
    # delete a single Object in the simulator
    def del_object(self, obj_id):
        """
            Delete an object/model from the simulator.

            Parameters:
                obj_id      -- name of the object/model

            Returns:
                True/False dependent on success/failure.
        """
        result = self._remove(obj_id)
        if result:
            self._objects.pop(obj_id, None)
        return result

    ########################################################
    # clean up
    def close(self, delete_objects=True):
        """Delete the created objects (optional) and stop the communication with the simulator."""
        if self._closed:
            return
        self._closed = True
        try:
            if delete_objects:
                self.del_all()
        except Exception:
            pass
        atexit.unregister(self._atexit_cleanup)

    def __del__(self):
        try:
            self.close()
        except AttributeError:
            pass
