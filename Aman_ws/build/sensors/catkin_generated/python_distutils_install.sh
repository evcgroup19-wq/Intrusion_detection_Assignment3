#!/bin/sh

if [ -n "$DESTDIR" ] ; then
    case $DESTDIR in
        /*) # ok
            ;;
        *)
            /bin/echo "DESTDIR argument must be absolute... "
            /bin/echo "otherwise python's distutils will bork things."
            exit 1
    esac
fi

echo_and_run() { echo "+ $@" ; "$@" ; }

echo_and_run cd "/home/jetbot/Aman_ENV/EVC/Aman_ws/src/sensors"

# ensure that Python install destination exists
echo_and_run mkdir -p "$DESTDIR/home/jetbot/Aman_ENV/EVC/Aman_ws/install/lib/python2.7/dist-packages"

# Note that PYTHONPATH is pulled from the environment to support installing
# into one location when some dependencies were installed in another
# location, #123.
echo_and_run /usr/bin/env \
    PYTHONPATH="/home/jetbot/Aman_ENV/EVC/Aman_ws/install/lib/python2.7/dist-packages:/home/jetbot/Aman_ENV/EVC/Aman_ws/build/lib/python2.7/dist-packages:$PYTHONPATH" \
    CATKIN_BINARY_DIR="/home/jetbot/Aman_ENV/EVC/Aman_ws/build" \
    "/usr/bin/python2" \
    "/home/jetbot/Aman_ENV/EVC/Aman_ws/src/sensors/setup.py" \
     \
    build --build-base "/home/jetbot/Aman_ENV/EVC/Aman_ws/build/sensors" \
    install \
    --root="${DESTDIR-/}" \
    --install-layout=deb --prefix="/home/jetbot/Aman_ENV/EVC/Aman_ws/install" --install-scripts="/home/jetbot/Aman_ENV/EVC/Aman_ws/install/bin"
