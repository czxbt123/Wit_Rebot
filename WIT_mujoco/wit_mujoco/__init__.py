"""统一的多产品 MuJoCo 后端。"""

from .registry import ProductSpec, available_products, load_model, load_product

__all__ = ["ProductSpec", "available_products", "load_model", "load_product"]
