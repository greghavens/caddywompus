"""A button that asks for a text and sends it to the palette's page."""

import os

import cw.core

from ... import config
from ...lib import fusionAddInUtils as futil

app = cw.core.Application.get()
ui = app.userInterface

CMD_ID = f'{config.COMPANY_NAME}_{config.ADDIN_NAME}_paletteSend'
CMD_NAME = 'Send to Palette Sample'
CMD_DESCRIPTION = 'Sends a text to the HTML palette.'
IS_PROMOTED = False
ICON_FOLDER = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'resources', '')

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
    """Removes the button and the command."""
    panel = ui.workspaces.itemById(config.WORKSPACE_ID).toolbarPanels.itemById(config.PANEL_ID)
    control = panel.controls.itemById(CMD_ID)
    if control:
        control.deleteMe()
    definition = ui.commandDefinitions.itemById(CMD_ID)
    if definition:
        definition.deleteMe()


def command_created(args: cw.core.CommandCreatedEventArgs):
    """Asks for the text to send."""
    args.command.commandInputs.addStringValueInput('message', 'Message', 'Hello')
    futil.add_handler(args.command.execute, command_execute, local_handlers=local_handlers)
    futil.add_handler(args.command.destroy, command_destroy, local_handlers=local_handlers)


def command_execute(args: cw.core.CommandEventArgs):
    """Sends the text when the palette is open."""
    message = args.command.commandInputs.itemById('message').value
    palette = ui.palettes.itemById(config.PALETTE_ID)
    if palette:
        palette.sendInfoToHTML('updateMessage', message)
    else:
        ui.messageBox('Show the palette first.')


def command_destroy(_args: cw.core.CommandEventArgs):
    local_handlers.clear()
