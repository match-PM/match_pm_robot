"""Start the PM Robot Tools Importer GUI:  python run_importer.py"""

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

from pm_importer.gui.main_window import main  # noqa: E402

if __name__ == "__main__":
    sys.exit(main())
