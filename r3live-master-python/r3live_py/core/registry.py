import importlib


def create_instance(qualified_class_path: str, **kwargs):
    """按模块路径创建实例，例如：
    qualified_class_path = "r3live_py.modules.classic.esikf_estimator.Estimator"
    """
    module_path, _, class_name = qualified_class_path.rpartition(".")
    if not module_path:
        raise ValueError(f"invalid class path: {qualified_class_path}")
    module = importlib.import_module(module_path)
    cls = getattr(module, class_name)
    return cls(**kwargs)

