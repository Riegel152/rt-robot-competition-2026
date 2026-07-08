from __future__ import annotations

import site
import sys
import tempfile
from pathlib import Path

from packaging.version import Version


def ensure_isaaclab_source_paths() -> None:
    """Put Isaac Lab source package roots before the outer pip wrapper package."""

    candidates: list[Path] = []
    for site_dir in site.getsitepackages():
        source_root = Path(site_dir) / "isaaclab" / "source"
        if source_root.exists():
            candidates.extend(
                [
                    source_root / "isaaclab",
                    source_root / "isaaclab_assets",
                    source_root / "isaaclab_tasks",
                    source_root / "isaaclab_rl",
                ]
            )

    for path in reversed([p for p in candidates if p.exists()]):
        text = str(path)
        if text in sys.path:
            sys.path.remove(text)
        sys.path.insert(0, text)


def _find_isaacsim_extension_root(extension_name: str) -> Path | None:
    for site_dir in site.getsitepackages():
        root = Path(site_dir) / "isaacsim" / "exts" / extension_name
        if root.exists():
            return root
    return None


def make_local_gui_experience() -> Path:
    """Create a local GUI experience compatible with the installed Isaac Sim pip bundle."""

    source: Path | None = None
    source_root: Path | None = None
    for site_dir in site.getsitepackages():
        isaaclab_root = Path(site_dir) / "isaaclab"
        candidate = isaaclab_root / "apps" / "isaaclab.python.kit"
        if candidate.exists():
            source = candidate
            source_root = isaaclab_root / "source"
            break
    if source is None or source_root is None or not source_root.exists():
        raise RuntimeError("Cannot find Isaac Lab GUI experience: isaaclab.python.kit")

    cache_dir = Path(tempfile.gettempdir()) / "rt_robot_isaaclab"
    cache_dir.mkdir(parents=True, exist_ok=True)
    target = cache_dir / "isaaclab.python.local_gui.kit"

    text = source.read_text(encoding="utf-8")
    text = text.replace(
        '"isaacsim.asset.importer.urdf" = {version = "2.4.31", exact = true}',
        '"isaacsim.asset.importer.urdf" = {version = "2.4.30", exact = true}',
    )
    text = text.replace(
        '"${app}/../source", # needed to find extensions in Isaac Lab',
        f'"{source_root.as_posix()}", # needed to find extensions in Isaac Lab',
    )
    text = text.replace(
        "vulkan = true # Explicitly enable Vulkan (on by default on Linux, off by default on Windows)",
        "vulkan = false # Use D3D12 on Windows; Vulkan viewport startup is unstable on this laptop",
    )
    text = text.replace(
        'rendergraph.mgpu.backend = "copyQueue" # In MGPU configurations, This setting can be removed if IOMMU is disabled for better performance, copyQueue improves stability and performance when IOMMU is enabled',
        'rendergraph.mgpu.backend = "copyQueue" # In MGPU configurations, copyQueue improves stability when IOMMU is enabled\nrenderer.multiGpu.enabled = false\nrenderer.multiGpu.autoEnable = false\nrenderer.multiGpu.maxGpuCount = 1',
    )
    text = text.replace("resolution.height = 720", "resolution.height = 600")
    text = text.replace("resolution.width = 1280", "resolution.width = 960")
    text = text.replace('title = "Isaac Lab Python"', 'title = "Isaac Lab Python Local GUI"', 1)
    target.write_text(text, encoding="utf-8")
    return target


def enable_local_urdf_importer() -> None:
    """Enable the locally installed URDF importer for Isaac Sim pip installs.

    Isaac Lab 2.3 pins Isaac Sim 5.1 URDF conversion to extension version 2.4.31.
    The Isaac Sim 5.1.0 pip bundle installed on this machine ships 2.4.30 locally,
    so we use the local extension instead of asking Kit to download 2.4.31.
    """

    extension_name = "isaacsim.asset.importer.urdf"
    extension_root = _find_isaacsim_extension_root(extension_name)
    if extension_root is None:
        raise RuntimeError(f"Cannot find local Isaac Sim extension: {extension_name}")

    root_text = str(extension_root)
    if root_text not in sys.path:
        sys.path.insert(0, root_text)

    import isaacsim

    extension_pkg_root = extension_root / "isaacsim"
    pkg_text = str(extension_pkg_root)
    if extension_pkg_root.exists() and pkg_text not in isaacsim.__path__:
        isaacsim.__path__.append(pkg_text)

    import omni.kit.app

    manager = omni.kit.app.get_app().get_extension_manager()
    if not manager.is_extension_enabled(extension_name):
        manager.set_extension_enabled_immediate(extension_name, True)

    import isaaclab.sim.converters.urdf_converter as urdf_converter

    # Keep the converter on the local extension. The class reads this module
    # global at construction time, so this patch avoids enabling missing 2.4.31.
    urdf_converter.get_isaac_sim_version = lambda: Version("5.0")

    def _get_urdf_import_config_compat(self):
        import omni.kit.commands

        _, import_config = omni.kit.commands.execute("URDFCreateImportConfig")

        import_config.set_distance_scale(1.0)
        import_config.set_make_default_prim(True)
        import_config.set_create_physics_scene(False)

        import_config.set_density(self.cfg.link_density)
        import_config.set_convex_decomp(self.cfg.collider_type == "convex_decomposition")
        import_config.set_collision_from_visuals(self.cfg.collision_from_visuals)
        import_config.set_merge_fixed_joints(self.cfg.merge_fixed_joints)
        if hasattr(import_config, "set_merge_fixed_ignore_inertia"):
            import_config.set_merge_fixed_ignore_inertia(self.cfg.merge_fixed_joints)

        import_config.set_fix_base(self.cfg.fix_base)
        import_config.set_self_collision(self.cfg.self_collision)
        import_config.set_parse_mimic(self.cfg.convert_mimic_joints_to_normal_joints)
        import_config.set_replace_cylinders_with_capsules(self.cfg.replace_cylinders_with_capsules)

        return import_config

    urdf_converter.UrdfConverter._get_urdf_import_config = _get_urdf_import_config_compat

    from isaacsim.asset.importer.urdf._urdf import acquire_urdf_interface  # noqa: F401
