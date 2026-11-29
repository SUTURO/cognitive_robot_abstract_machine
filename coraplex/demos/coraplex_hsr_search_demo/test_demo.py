#!/usr/bin/env python
"""
Run the HSR search demo without a viewer or RoboKudo, the world model seeing instead.
"""

from __future__ import annotations

import demo

if __name__ == "__main__":
    demo.main(headless=True, perceives=False)
