"""A button that shows an HTML palette and answers the messages its page sends."""

import json
import os
from datetime import datetime

import cw.core

from ... import config
from ...lib import fusionAddInUtils as futil

app = cw.core.Application.get()
ui = app.userInterface

CMD_ID = f'{config.COMPANY_NAME}_{config.ADDIN_NAME}_paletteShow'
CMD_NAME = 'Show Palette Sample'
CMD_DESCRIPTION = 'Shows an HTML palette that can talk to the add-in.'
IS_PROMOTED = True
ICON_FOLDER = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'resources', '')
PALETTE_NAME = 'Palette Sample'
PALETTE_URL = os.path.join(
    os.path.dirname(os.path.abspath(__file__)), 'resources', 'html', 'index.html'
).replace('\\', '/')
PALETTE_DOCKING = cw.core.PaletteDockingStates.PaletteDockStateRight

local_handlers = []


def start():
    """Creates the command and its button."""
    definition = ui.commandDefinitions.addButtonDefinition(
        CMD_ID, CMD_NAME, CMD_DESCRIPTION, ICON_FOLDER)
    futil.add_handler(definition.commandCreated, command_created)
    panel = ui.workspaces.itemById(config.WORKSPACE_ID).toolbarPanels.itemById(config.PANEL_ID)
    control = panel.controls.addCommand(definition)
    control.isPromoted = IS_PROMOTED


def stop():
    """Removes the button, the command and the palette."""
    panel = ui.workspaces.itemById(config.WORKSPACE_ID).toolbarPanels.itemById(config.PANEL_ID)
    control = panel.controls.itemById(CMD_ID)
    if control:
        control.deleteMe()
    definition = ui.commandDefinitions.itemById(CMD_ID)
    if definition:
        definition.deleteMe()
    palette = ui.palettes.itemById(config.PALETTE_ID)
    if palette:
        palette.deleteMe()


def command_created(args: cw.core.CommandCreatedEventArgs):
    """The command has no dialog: it acts at once."""
    futil.add_handler(args.command.execute, command_execute, local_handlers=local_handlers)
    futil.add_handler(args.command.destroy, command_destroy, local_handlers=local_handlers)


def command_execute(_args: cw.core.CommandEventArgs):
    """Shows the palette, creating it the first time."""
    palette = ui.palettes.itemById(config.PALETTE_ID)
    if palette is None:
        palette = ui.palettes.add(
            id=config.PALETTE_ID,
            name=PALETTE_NAME,
            htmlFileURL=PALETTE_URL,
            isVisible=True,
            showCloseButton=True,
            isResizable=True,
            width=400,
            height=500,
            useNewWebBrowser=True,
        )
        futil.add_handler(palette.closed, palette_closed)
        futil.add_handler(palette.navigatingURL, palette_navigating)
        futil.add_handler(palette.incomingFromHTML, palette_incoming)
    if palette.dockingState == cw.core.PaletteDockingStates.PaletteDockStateFloating:
        palette.dockingState = PALETTE_DOCKING
    palette.isVisible = True


def palette_closed(_args: cw.core.UserInterfaceGeneralEventArgs):
    futil.log(f'{CMD_NAME}: the palette was closed')


def palette_navigating(args: cw.core.NavigationEventArgs):
    """Opens links in the system browser instead of the palette."""
    if args.navigationURL.startswith('http'):
        args.launchExternally = True


def palette_incoming(args: cw.core.HTMLEventArgs):
    """Answers a message from the page with the time it arrived."""
    message = json.loads(args.data)
    ui.messageBox(f"The page sent: {message.get('arg1', '')}\n{message.get('arg2', '')}")
    args.returnData = f"Received at {datetime.now().strftime('%H:%M:%S')}"


def command_destroy(_args: cw.core.CommandEventArgs):
    local_handlers.clear()
