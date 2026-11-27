"""WIT 仓库多产品 ROS2 工作区管理。"""

from .registry import ProductSpec, available_products, load_product, validate_product

__all__ = ["ProductSpec", "available_products", "load_product", "validate_product"]
