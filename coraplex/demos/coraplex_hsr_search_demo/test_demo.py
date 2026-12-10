#!/usr/bin/env python
"""
Run the HSR search demo without a viewer and use the world model for perception.
"""

from __future__ import annotations

# %% imports
import demo

# %% demonstration
if __name__ == "__main__":
    demo.main(headless=True, perceives=False)
