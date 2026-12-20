# Source after Humble when using the workspace-local Jammy packages.
_rov2_root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../../.." && pwd)
_rov2_prefix="${ROV2_HARMONIC_PREFIX:-$_rov2_root/.local/harmonic}"
if [[ ! -x $_rov2_prefix/usr/bin/gz ]]; then
    echo "Gazebo Harmonic local runtime is missing: $_rov2_prefix" >&2
    unset _rov2_root _rov2_prefix
    return 1
fi

_rov2_lib="$_rov2_prefix/usr/lib/x86_64-linux-gnu"
_rov2_ros="$_rov2_prefix/opt/ros/humble"
_rov2_prepend_path() {
    local variable=$1 prefix=$2 previous=${!1-}
    case ":$previous:" in
        *":$prefix:"*) ;;
        *) export "$variable=$prefix${previous:+:$previous}" ;;
    esac
}

export ROV2_HARMONIC_PREFIX="$_rov2_prefix"
_rov2_prepend_path PATH "$_rov2_prefix/usr/bin"
_rov2_prepend_path LD_LIBRARY_PATH "$_rov2_ros/lib:$_rov2_lib:$_rov2_lib/OGRE-2.3"
_rov2_prepend_path AMENT_PREFIX_PATH "$_rov2_ros"
export GZ_CONFIG_PATH="$_rov2_prefix/usr/share/gz"
export GZ_SIM_INSTALL_PREFIX="$_rov2_prefix/usr"
_rov2_prepend_path RUBYLIB "$_rov2_prefix/usr/lib/ruby/3.0.0:$_rov2_lib/ruby/3.0.0:$_rov2_prefix/usr/lib/ruby/vendor_ruby"
_rov2_prepend_path GZ_SIM_SYSTEM_PLUGIN_PATH "$_rov2_lib/gz-sim-8/plugins"
_rov2_prepend_path GZ_SIM_PHYSICS_ENGINE_PATH "$_rov2_lib/gz-physics-7/engine-plugins"
_rov2_prepend_path GZ_GUI_PLUGIN_PATH "$_rov2_lib/gz-gui-8/plugins:$_rov2_lib/gz-sim-8/plugins/gui"
_rov2_prepend_path GZ_RENDERING_PLUGIN_PATH "$_rov2_lib/gz-rendering-8/engine-plugins"
# OGRE2 resolves this variable as one directory, rather than a path list.
export GZ_RENDERING_RESOURCE_PATH="$_rov2_prefix/usr/share/gz/gz-rendering8"
_rov2_prepend_path OGRE2_RESOURCE_PATH "$_rov2_lib/OGRE-2.3/OGRE"
_rov2_prepend_path GZ_SIM_RESOURCE_PATH "$_rov2_prefix/usr/share/gz/gz-sim8/media"
_rov2_prepend_path QT_PLUGIN_PATH "$_rov2_lib/qt5/plugins"
_rov2_prepend_path QML2_IMPORT_PATH "$_rov2_lib/qt5/qml:$_rov2_lib/gz-sim-8/plugins/gui"
unset -f _rov2_prepend_path
unset _rov2_root _rov2_prefix _rov2_lib _rov2_ros
