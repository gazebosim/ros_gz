Executables
===========

All executables are invoked through ``ros2 run ros_gz_sim <name>`` or the
equivalent launch actions.

gzserver
--------

Runs :cpp:class:`ros_gz_sim::GzServer` either standalone or as a composable
node.  Accepts ROS parameters:

- ``world_sdf_file`` — path to an SDF world.
- ``world_sdf_string`` — inline SDF.
- ``initial_sim_time`` — seconds the simulated clock starts at.
- ``verbosity_level`` — Gazebo verbosity, 0 (fatal) to 4 (debug).
- ``simulation_interfaces`` — offer the ROS simulation interfaces (default
  ``true``). They make Gazebo serialize the state of the world while it runs;
  ``false`` leaves them out.

.. code-block:: bash

   ros2 run ros_gz_sim gzserver --ros-args -p world_sdf_file:=shapes.sdf

Use the :class:`ros_gz_sim.actions.GzServer` launch action to embed this in a
larger launch file.

create
------

Spawns an entity using the Gazebo transport protocol directly.  Takes either
ROS parameters or command line flags (``--help`` for the full list).  Flags
also accept the single-dash form, e.g. ``-world default``.

.. code-block:: bash

   ros2 run ros_gz_sim create \
       --world default \
       --file https://fuel.gazebosim.org/1.0/openrobotics/models/Gazebo \
       --name my_gazebo \
       --entity_namespace my_gazebo \
       --x 0 --y 0 --z 0.5

Use ``--entity_namespace`` to set the namespace for the spawned entity. If
``--entity_namespace`` is not set or is set to an empty string, the namespace
behavior follows the source SDF file. The ``{name}`` placeholder is also
supported and will be replaced by the final spawned entity name.

``create`` is preferred over ``spawn_entity`` when you already have a running
Gazebo transport channel and do not want the ROS service layer.

spawn_entity
------------

Invokes :cpp:class:`EntitySpawner` to spawn via the
``ros_gz_interfaces/srv/SpawnEntity`` ROS service.  Prefer this in launch
files because it plays nicely with ROS event handlers and parameters.

.. code-block:: bash

   ros2 run ros_gz_sim spawn_entity \
       --name my_robot --sdf_filename /path/to/robot.sdf \
       --pos 0 0 0.1

Orientation may be passed either as a quaternion (``--quat X Y Z W``) or
Euler angles in radians (``--euler ROLL PITCH YAW``), but not both.  See
:cpp:func:`parse_arguments`.

Use ``--world`` to choose the world, see `Selecting the world`_.

remove
------

Removes an entity via Gazebo transport.  Takes the ROS parameters ``world``
(optional; the first world reported by Gazebo is used if omitted) and
``entity_name``:

.. code-block:: bash

   ros2 run ros_gz_sim remove --ros-args -p world:=default -p entity_name:=my_gazebo

delete_entity
-------------

Invokes :cpp:class:`EntityDeleter` against
``ros_gz_interfaces/srv/DeleteEntity``:

.. code-block:: bash

   ros2 run ros_gz_sim delete_entity --name my_robot

An entity can be identified by name, numeric id, or type; unused identifiers
may be omitted.  Use ``--world`` to choose the world, see
`Selecting the world`_.

set_entity_pose
---------------

Invokes :cpp:class:`EntityPoseSetter` against
``ros_gz_interfaces/srv/SetEntityPose``:

.. code-block:: bash

   ros2 run ros_gz_sim set_entity_pose \
       --name my_robot --pos 1 2 0.5

The entity is identified by ``--name`` or ``--id``.  Orientation may be passed
either as a quaternion (``--quat X Y Z W``) or Euler angles in radians
(``--euler ROLL PITCH YAW``), but not both.  Use ``--world`` to choose the
world, see `Selecting the world`_.

Selecting the world
-------------------

``spawn_entity``, ``delete_entity`` and ``set_entity_pose`` call the ROS
services ``/world/<world_name>/create``, ``/world/<world_name>/remove`` and
``/world/<world_name>/set_pose``, which ``ros_gz_bridge`` has to offer.  Choose
the world with ``--world``:

.. code-block:: bash

   ros2 run ros_gz_sim set_entity_pose --world shapes --name box --pos 3 2 1

If ``--world`` is omitted, Gazebo is asked for the world it is running.  If there
are several worlds or servers, the tool exits with an error and ``--world`` is
required.

If no Gazebo server is found within 30 seconds, for example because it can't be
reached from this host, the world ``default`` is used if its ROS service exists.
Otherwise, or if a server is found but doesn't report its world, the tool exits
with an error.  Pass ``--world`` to avoid the wait.

ROS remappings apply to these services, also when checking if the service of the
world ``default`` exists.

Reference Launch Files
----------------------

``ros_gz_sim`` installs reference launch files that compose the executables
above.  Each one ships in both Python (``.launch.py``) and frontend XML
(``.launch``) formats:

- ``gz_sim.launch.py`` — full server + GUI.
- ``gz_server.launch.py`` — server only.
- ``gz_spawn_model.launch.py`` — wrap ``create``.
- ``gz_remove_model.launch.py`` — wrap ``remove``.
- ``ros_gz_sim.launch.py`` — ``gz_server`` plus ``ros_gz_bridge``.
- ``ros_gz_spawn_model.launch.py`` — spawn an entity and bridge it.

They are intended as copy-paste templates — point your own launch file at the
one that matches your setup and override arguments from the outside.
