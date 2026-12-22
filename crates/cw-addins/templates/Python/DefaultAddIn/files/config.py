"""Settings shared by every command of the add-in."""

import os

# When true, failures show a message box as well as being logged.
DEBUG = True

# The add-in's folder name; prefixes every id so that two add-ins never collide.
ADDIN_NAME = os.path.basename(os.path.dirname(__file__))
COMPANY_NAME = 'MyCompany'

# Where the commands' buttons go.
WORKSPACE_ID = 'FusionSolidEnvironment'
PANEL_ID = 'SolidScriptsAddinsPanel'

# The palette the palette commands share.
PALETTE_ID = f'{COMPANY_NAME}_{ADDIN_NAME}_palette'
