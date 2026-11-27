"""Unified Isaac Sim backend for the supported robot products."""

from .registry import PRODUCT_IDS, ProductSpec, load_product

__all__ = ["PRODUCT_IDS", "ProductSpec", "load_product"]
__version__ = "0.1.0"
