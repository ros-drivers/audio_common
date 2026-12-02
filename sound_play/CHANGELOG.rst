^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package sound_play
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

0.4.2 (2026-12-01)
------------------
* Merge pull request `#291 <https://github.com/ros-drivers/audio_common/issues/291>`_ from iory/sound-play-preempt
  [sound_play] Preempt the playing goal instead of finishing it under an aborted handle
* Merge pull request `#290 <https://github.com/ros-drivers/audio_common/issues/290>`_ from iory/fix-sound-play-idle-deadlock
  [sound_play] Fix deadlock in the idle timer after an action goal
* [sound_play] Preempt the playing goal instead of finishing it under an aborted handle
  handle_accepted_cb aborts the active goal when a new one arrives, but
  execute_cb kept playing the old sound to its end and then called succeed()
  on the aborted handle, so rcl_action raised "invalid transition from state
  ABORTED with event SUCCEED" (and ABORT from the except branch). The new
  goal meanwhile waited on the mutex for the old sound to finish.
  execute_cb now stops the sound as soon as its goal is no longer active,
  skips goals aborted while they waited for the mutex, and only sets a
  terminal state on a goal that is still active.
* [sound_play] Fix deadlock in the idle timer after an action goal
  spin_once() held self.mutex around idle_loop(), and idle_loop() calls
  cleanup(), which takes the same mutex again. self.mutex is a
  threading.Lock, so whenever a sound was still cached when the timer
  fired, the timer thread blocked forever inside cleanup(). From then on
  no sound_play action goal and no robotsound message was processed:
  execute_cb() waits for the mutex, and the robotsound subscription
  shares the timer's callback group.
  It reliably happens right after the first action goal. execute_cb()
  holds the mutex while the sound plays, the timer clears the caches in
  init_vars() and then waits for the mutex, execute_cb() caches its sound
  meanwhile, and the timer finds it once it gets the lock. Observed with
  the voicevox text-to-speech of jsk_3rdparty on Jazzy: the first goal
  succeeded, every later one was accepted and never finished.
  Making the lock reentrant removes the deadlock but not the wait: the
  idle loop sleeps and polls for up to 10 s, and each later goal waited
  for it (about 12.5 s per goal). So spin_once() no longer takes the
  mutex at all; cleanup() takes it for the part that touches the caches.
  With this, five goals in a row each finished in 1.4-2.0 s.
  test/test_soundplay_node.py calls the node's methods with stand-in
  sounds (no audio device needed) and checks that spin_once() returns
  with a sound cached and that the mutex is free while the idle loop
  waits. Both tests fail without this change and pass with it.
* Contributors: Iori Yanokura, Shingo Kitagawa

0.4.1 (2026-09-24)
------------------
* Merge pull request `#287 <https://github.com/ros-drivers/audio_common/issues/287>`_ from tomkimsour/fix/make-sound-play-action-cancel
  make soundplay_node cancel
* Merge pull request `#286 <https://github.com/ros-drivers/audio_common/issues/286>`_ from tomkimsour/fix/remove-wrong-detroyer-call
  remove destroy timer from SoundType object
* make soundplay_node cancel
* remove destroy timer from SoundType object
* Merge pull request `#277 <https://github.com/ros-drivers/audio_common/issues/277>`_ from tomkimsour/port_sound_play_h_to_ros2
  Port sound_play.h to ros2
* remove unused cmake rules
* fix formatting mistake
* declare rclpp as build export depend and remove unused build dep
* Update sound_play/include/sound_play/sound_play.hpp
  Co-authored-by: Shingo Kitagawa <knorth55@users.noreply.github.com>
* revert formatting
* remove linting and format
* add cmake auto depenedency
* bump cmake version to humble default cmake version
* add mock test
* add comment to what arguments do
* remove mutex and replace quiet with atomic, also remove check for the node as it is build from the constructor
* add some remarks on the code
* add test template
* add sound play msgs dependency and tests with ament_cmake_auto
* rename sound_play.h to hpp file following ros2 cpp guidelines
* fix xmllint
* Port sound_play.h to ROS2
* Split sound_play interface out into sound_play_msgs package
* Contributors: Roland Arsenault, Shingo Kitagawa, Thomas Ung, thomasung

0.4.0 (2026-04-14)
------------------
* Merge pull request `#267 <https://github.com/ros-drivers/audio_common/issues/267>`_ from knorth55/ros2-fix-rolling
  replace ament_target_dependencies
* remove CMAKE_CXX flags
* Merge pull request `#264 <https://github.com/ros-drivers/audio_common/issues/264>`_ from knorth55/ros2-sound-play-msgs
  split sound_play_msgs package
* follow review
* Merge pull request `#262 <https://github.com/ros-drivers/audio_common/issues/262>`_ from knorth55/ros2-remove-error
  remove unnecessary logerror
* modify python code
* add sound_play_msgs package
* remove unnecessary logerror
* Merge pull request `#260 <https://github.com/ros-drivers/audio_common/issues/260>`_ from peci1/ros2-encodings
  add support for different encodings
* add support for different encodings
* Merge remote-tracking branch 'origin/ros2' into feature/qos
* Merge pull request `#255 <https://github.com/ros-drivers/audio_common/issues/255>`_ from knorth55/fix-245
  Fix `#245 <https://github.com/ros-drivers/audio_common/issues/245>`_
* set feedback first
* Merge pull request `#224 <https://github.com/ros-drivers/audio_common/issues/224>`_ from knorth55/ros2-backport
* refactor is_speaking
* fix typo causing file open issue
* add default_voice in soundplay_node.launch
* Improve is_speaking by checking goal status
* Merge pull request `#217 <https://github.com/ros-drivers/audio_common/issues/217>`_ from knorth55/ros2-missing-buildtool-depend
* add rosidl_generator_py in buildtool_depend
* Merge pull request `#178 <https://github.com/ros-drivers/audio_common/issues/178>`_ from knorth55/ros2
* sound_play: migrate to ros2
* Merge pull request `#176 <https://github.com/ros-drivers/audio_common/issues/176>`_ from iory/is-speeching
* Add is_speaking.py to catkin_install_python
* Fixed name speeching to speaking
* Add is_speeching node for checking robot is speaking
* Contributors: Martin Pecka, Shingo Kitagawa, Tatsuro Sakaguchi, iory

0.3.12 (2021-09-01)
-------------------
* Merge pull request `#175 <https://github.com/ros-drivers/audio_common/issues/175>`_ from iory/rate
  Modified loop rate for action execution
* Modified loop rate for action execution
* Merge pull request `#131 <https://github.com/ros-drivers/audio_common/issues/131>`_ from yann-bourrigault/master
  Handle playing sound in loop
* import GObject in try section
* Merge pull request `#174 <https://github.com/ros-drivers/audio_common/issues/174>`_ from iory/cache
  Add arg2 information for cache
* Add arg2 information for cache
* Merge pull request `#173 <https://github.com/ros-drivers/audio_common/issues/173>`_ from knorth55/replace-sound-client
* Merge pull request `#172 <https://github.com/ros-drivers/audio_common/issues/172>`_ from knorth55/start-action-after-init
  [sound_play] start ActionServer after initialize in soundplay_node.py
* Merge pull request `#171 <https://github.com/ros-drivers/audio_common/issues/171>`_ from knorth55/set-aborted
  [sound_play] add proper set_aborted in soundplay_node.py
* add replace in sendMsg
* start actionserver after initialize in soundplay_node.py
* add proper set_aborted in soundplay_node.py
* Merge branch 'master' into master
* Handle playing sound repeatedly
* Contributors: Shingo Kitagawa, Yann BOURRIGAULT, iory

0.3.11 (2021-04-08)
-------------------
* Merge pull request `#167 <https://github.com/ros-drivers/audio_common/issues/167>`_ from k-okada/fix_155
* Use rospy.myargv() instead of sys.argv to support remapping
* Contributors: Kei Okada, Shingo Kitagawa

0.3.10 (2021-01-07)
-------------------

0.3.9 (2020-10-22)
------------------

0.3.8 (2020-09-13)
------------------
* Merge pull request `#155 <https://github.com/ros-drivers/audio_common/issues/155>`_ from garaemon/use-myargv
  Use rospy.myargv() instead of sys.argv to support remapping
* Use rospy.myargv() instead of sys.argv to support remapping
* Merge pull request `#154 <https://github.com/ros-drivers/audio_common/issues/154>`_ from mikaelarguedas/fix_say_python3
* update to support no iso-8859-15 language (`#1 <https://github.com/ros-drivers/audio_common/issues/1>`_)
  * support non iso-8859-15 language
  * encode only for python2
* convert items to an iterator
* make cleanup compatible with Python 3
* catch AttributeError to handle python3 strings
* Contributors: Mikael Arguedas, Ryohei Ueda, Shingo Kitagawa

0.3.7 (2020-08-08)
------------------
* Merge pull request `#149 <https://github.com/ros-drivers/audio_common/issues/149>`_ from garaemon/specify-topic-to-play-sound
  Support use different topic and actionlib to play sound
* Support use different topic and actionlib to play sound
  * Add two keywords to the constructor of SoundClient class in order to
  specify actionlib namespace and topic name to play sound.
  * See `#119 <https://github.com/ros-drivers/audio_common/issues/119>`_.
* Merge pull request `#144 <https://github.com/ros-drivers/audio_common/issues/144>`_ from ros-drivers/knorth55-patch-1
* add gstreamer1.0-alsa exec_depend in sound_play
* Contributors: Ryohei Ueda, Shingo Kitagawa

0.3.6 (2020-05-29)
------------------
* Merge pull request `#140 <https://github.com/ros-drivers/audio_common/issues/140>`_ from knorth55/support-python3
  fix syntax for python3
* Merge pull request `#141 <https://github.com/ros-drivers/audio_common/issues/141>`_ from knorth55/add-maintainer
  add maintainer
* add maintainer
* fix syntax for python3
* Contributors: Shingo Kitagawa

0.3.5 (2020-04-28)
------------------
* Merge pull request `#133 <https://github.com/ros-drivers/audio_common/issues/133>`_ from knorth55/noetic-build
* remove unnecessary shebang
* use setuptools instead of distutils.core
* use package format=3 for python3
* refactor CMakeLists.txt
* use catkin_install_python for python shebang
* Merge pull request `#135 <https://github.com/ros-drivers/audio_common/issues/135>`_ from knorth55/add-travis
* disable sound_play test
* Contributors: Shingo Kitagawa

0.3.4 (2020-04-02)
------------------
* Merge pull request `#126 <https://github.com/ros-drivers/audio_common/issues/126>`_ from itohdak/fix-Gstreamer-memory-leak
  [sound_play/scripts/soundplay_node.py] fix Gstreamer memory leak
* Merge pull request `#123 <https://github.com/ros-drivers/audio_common/issues/123>`_ from 708yamaguchi/fix-encode
  Do not encode text when using langages which ISO-8859-15 does not support
* [sound_play/scripts/soundplay_node.py] fix Gstreamer memory leak
* do not encode text when using langages which ISO-8859-15 does not support
* Merge pull request `#118 <https://github.com/ros-drivers/audio_common/issues/118>`_ from v4hn/patch-1
  use default audio output by default
* use default audio output by default
  Not specifying a sound device defaults to *the first* sound device starting from Ubuntu 16.04., not to the one configured as default.
  The change is backward compatible and tested on ROS indigo and kinetic on a PR2 robot.
* Merge pull request `#110 <https://github.com/ros-drivers/audio_common/issues/110>`_ from gerardcanal/master
  Encoded text to be said in ISO-8859-15
* Merge branch 'master' of github.com:ros-drivers/audio_common
* Sound play: Encoded file to be said in ISO-8859-15 so that accents in languages such as Spanish, Catalan or French are correctly pronounced (based on http://festcat.talp.cat/en/usage.php which says festival expects ISO-8859-15 encoding)
* Contributors: Austin, Gerard Canal, Michael Görner, Naoya Yamaguchi, Shingo Kitagawa, itohdak

0.3.3 (2018-05-22)
------------------
* Fix gstreamer errors. Fixes `#108 <https://github.com/ros-drivers/audio_common/issues/108>`_
* Contributors: trainman419

0.3.2 (2018-05-02)
------------------
* [sound_play] add option to select audio device to play / record (`#87 <https://github.com/ros-drivers/audio_common/issues/87>`_)
  * [sound_play] add option to select audio device to play
  * [sound_play] reformat README to markdown; add usage to set device via rosparam
  * audio_capture: add option for selecting device to use
  * audio_play: add option to select device for playing audio
  * add device argument to launch files
  Conflicts:
  audio_capture/launch/capture.launch
  audio_capture/launch/capture_to_file.launch
  audio_capture/src/audio_capture.cpp
  audio_play/launch/play.launch
  sound_play/scripts/soundplay_node.py
* Merge pull request `#95 <https://github.com/ros-drivers/audio_common/issues/95>`_ from yujinrobot/volume_check
  [sound_play] volume check for cached sounds
* [sound_play] checks if sound's Gst instance's volume has changed and resets it
* Contributors: Austin, Naveed Usmani, Yuki Furuta

0.3.1 (2016-08-28)
------------------
* Update to new gstreamer rosdeps
* Update sound_play to gstreamer 1.0
* remove chance of uninitialised variable being called in a subscriber callback.
* Add changelogs
* Issue: The error checks for missing publisher/action client in sendMsg were inverted.
  The non-blocking brach tested the action client while the blocking branch
  tested the publisher.
  Fix: Inverted the blocking boolean for both branchs.
* sound_play: Fix build with -DCATKIN_ENABLE_TESTING=OFF.
  https://bugs.gentoo.org/show_bug.cgi?id=567466
* [soundplay_node] fix resources not being released on dict cleanup
  This was resulting in the number of sink inputs reaching the maximum threshold,
  (32 on ubuntu 14.04 with pulseaudio 4.0) after which no more sounds could be
  played by the node. It would only happen if the rate of sounds being played was
  slower than the dictionary cleanup.
* depend on actionlib.
* Introduce unit test to ensure soundclient is started correctly.
* Example of using the explicit blocking parameter to override the class setting.
* SoundClient can also explicitly specify whether or not to block while playing the sound.
  Each play/repeat/say/... method can take an option blocking=True|False argument (using **kwargs), which over-rides the class-wide setting.
* Merge pull request #62 from felixduvallet/set_queue_size
  Set queue_size in soundplay_node Publisher
* do both in same script.
* Added script showing the various blocking/non-blocking ways of using SoundClient.
* removed trailing whitespace only
* loginfo -> logdebug.
* Slightly more condensed version of thresholding.
* Enable blocking calls inside libsoundplay's SoundClient.
  This makes use of the actionlib interface provided by soundplay_node, by ensuring SoundClient receives a response before returning.
  Turn this on by: SoundClient(blocking=true).
* Use new-style python classes (inherits from object).
* removed trailing whitespace.
* Set the volume in each of the sound_play actionlib tests.
  This makes the script actually play the sounds it requests.
* Specify queue size explicitly.
  Removed warning message printed each time soundplay_node was started.
* remove trailing whitespace only.
* Change wiki urls
* Fix test target name collision. Fixes #49
* sound_play: cpp header conforms to the style guide
* sound_play: update scripts to allow volume to be set
* sound_play: updated tests to include volume changes
* sound_play: add ability to specify volume at which to play sounds
  Also changed error to warning as per todo
* sound_play: fix indentation and comment inconsistencies
* sound_play: remove some raw prints cluttering output
* sound_play: added queue_size to SoundClient init
  Should prevent warning being displayed whenever the client is created.
  Fixes issue #43
* add simple-actionlib functionality to sound_play
* sound_play: Added functions to play files relative to a package path
* Update maintainer email
* Contributors: Alexis Ballier, Austin, Daniel Stonier, David V. Lu, Felix Duvallet, Matthias Nieuwenhuisen, Michal Staniaszek, Neowizard, aginika, trainman419

0.2.11 (2016-02-16)
-------------------
* Add changelogs
* Fix bug in say.py. Fixes `#72 <https://github.com/ros-drivers/audio_common/issues/72>`_
* Contributors: trainman419

0.2.10 (2016-01-21)
-------------------
* Add changelogs
* Issue: The error checks for missing publisher/action client in sendMsg were inverted.
  The non-blocking brach tested the action client while the blocking branch
  tested the publisher.
  Fix: Inverted the blocking boolean for both branchs.
* sound_play: Fix build with -DCATKIN_ENABLE_TESTING=OFF.
  https://bugs.gentoo.org/show_bug.cgi?id=567466
* Contributors: Alexis Ballier, Neowizard, trainman419

0.2.9 (2015-12-02)
------------------
* Add changelogs
* [soundplay_node] fix resources not being released on dict cleanup
  This was resulting in the number of sink inputs reaching the maximum threshold,
  (32 on ubuntu 14.04 with pulseaudio 4.0) after which no more sounds could be
  played by the node. It would only happen if the rate of sounds being played was
  slower than the dictionary cleanup.
* depend on actionlib.
* Introduce unit test to ensure soundclient is started correctly.
* Example of using the explicit blocking parameter to override the class setting.
* SoundClient can also explicitly specify whether or not to block while playing the sound.
  Each play/repeat/say/... method can take an option blocking=True|False argument (using **kwargs), which over-rides the class-wide setting.
  Conflicts:
  sound_play/src/sound_play/libsoundplay.py
* do both in same script.
* Added script showing the various blocking/non-blocking ways of using SoundClient.
* removed trailing whitespace only
  Conflicts:
  sound_play/scripts/say.py
* loginfo -> logdebug.
* Enable blocking calls inside libsoundplay's SoundClient.
  This makes use of the actionlib interface provided by soundplay_node, by ensuring SoundClient receives a response before returning.
  Turn this on by: SoundClient(blocking=true).
  Conflicts:
  sound_play/src/sound_play/libsoundplay.py
* Use new-style python classes (inherits from object).
  Conflicts:
  sound_play/src/sound_play/libsoundplay.py
* removed trailing whitespace.
  Conflicts:
  sound_play/src/sound_play/libsoundplay.py
* Revert "Set the volume in each of the sound_play actionlib tests."
  This reverts commit 55ab08c882809fc6d21affb849a7dac9f1901867.
  Indigo-devel does not have the volume API
* Set the volume in each of the sound_play actionlib tests.
  This makes the script actually play the sounds it requests.
* Specify queue size explicitly.
  Removed warning message printed each time soundplay_node was started.
* remove trailing whitespace only.
* Fix wiki links
* Contributors: David V. Lu, Felix Duvallet, Michal Staniaszek, trainman419

0.2.8 (2015-10-02)
------------------
* Fix test target name collision. Fixes `#49 <https://github.com/ros-drivers/audio_common/issues/49>`_
* sound_play: remove some raw prints cluttering output
* sound_play: added queue_size to SoundClient init
  Should prevent warning being displayed whenever the client is created.
  Fixes issue `#43 <https://github.com/ros-drivers/audio_common/issues/43>`_
* add simple-actionlib functionality to sound_play
* sound_play: Added functions to play files relative to a package path
* Update maintainer email
* Contributors: Matthias Nieuwenhuisen, Michal Staniaszek, aginika, trainman419

0.2.7 (2014-07-25)
------------------

0.2.6 (2014-02-26)
------------------
* Fix path resolution in python soundplay lib.
* now importing roslib. closes `#33 <https://github.com/ros-drivers/audio_common/issues/33>`_
* Contributors: Piyush Khandelwal, trainman419

0.2.5 (2014-01-23)
------------------
* "0.2.5"
* Install sounds. Fixes `#29 <https://github.com/ros-drivers/audio_common/issues/29>`_.
* install sound_play.h and export include folder
* Contributors: ahendrix, trainman419, v4hn

0.2.4 (2013-09-10)
------------------
* Fix cmake ordering.
* Contributors: Austin Hendrix

0.2.3 (2013-07-15)
------------------
* Fix python.
* Contributors: Austin Hendrix

0.2.2 (2013-04-10)
------------------
* Actually add proper dependency on message generation.
* Reorder CMakeLists.txt.
* Contributors: Austin Hendrix

0.2.1 (2013-04-08 13:59)
------------------------

0.2.0 (2013-04-08 13:49)
------------------------
* Finish catkinizing audio_common.
* Start catkinizing sound_play.
* Fix typo in package.xml
* Versions and more URLs.
* Convert manifests to package.xml
* Ditch old makefiles.
* Use festival default voice from libsoundplay.
* Set myself as the maintainer.
* Fix filehandle leak and add debug statements.
* Updates manifest
* Updated manifests for rodep2
* Fixed sound_play
* Added test wave
* Cleaned up the test script
* Added default voice to say command
* Updated the gstreamer rosdeps
* Removed comment
* Added diagnostic_msgs to sound_play
* Added a rosdep.yaml file
* Added ability to use different festival voices
* Added exit(1) when import of pygame fails. This makes the error message easier to notice.
* Added Ubuntu platform tags to manifest
* Added a link to the troubleshooting wiki page in the diagnostic message as requested by `#4070 <https://github.com/ros-drivers/audio_common/issues/4070>`_.
* Took out the deprecated API.
* Sound play now publishes header timestamp in message. `#3822 <https://github.com/ros-drivers/audio_common/issues/3822>`_
* Cleaned up temp file generation when doing text to speach. Now uses the tempfile module.
* Adding missing export of headers for sound_play C++ API
* Changing node name for sound play diagnostics, `#3599 <https://github.com/ros-drivers/audio_common/issues/3599>`_
* Added test.launch to run sound server and a test client.
* Remove use of deprecated rosbuild macros
* Replaced review tag with standardized message
* Updated review status
* Added a launch file to start soundplay_node.py
* Made the sound_play client libraries be more explicit about what to do when the node is not running.
* Updated manifest description
* Updated copyright year
* fixed XML typo
* updated package description
* Added a copyright message.
* Removed debugging message from sound_play node.
* Added tests for new sound_play python API and fixed a few bugs.
* Fixed missing self arguments in sound_play libsoundplay.py
* Upgraded the python sound_play API
* Converted non-camelCase methods to camelCase in sound_play C++ API
* Changed Lock to RLock to fix `#2801 <https://github.com/ros-drivers/audio_common/issues/2801>`_
* Made the deprecation of SoundHandle into a warning.
* Added debug messages
* Updated soundplay_node to publish diagnostics and increased the number of active channels.
* Added diagnostic_msgs dependency to sound_play
* sound_play: Renamed SoundHandle to SoundClient. Added Sound-centric C++ API. Changed byte to int8 in msg file. Updated documentation.
* migration part 1
* Contributors: Austin Hendrix, Nate Koenig, blaise, blaisegassend, eitan, gerkey, kwc, nkoenig, watts, wheeler
