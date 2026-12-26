"""A button that opens a dialog with a text box and a distance, and reports both."""

import os

import cw.core

from ... import config
from ...lib import fusionAddInUtils as futil

app = cw.core.Application.get()
ui = app.userInterface

CMD_ID = f'{config.COMPANY_NAME}_{config.ADDIN_NAME}_cmdDialog'
CMD_NAME = 'Command Dialog Sample'
CMD_DESCRIPTION = 'Asks for a text and a distance, then shows them.'
IS_PROMOTED = True
ICON_FOLDER = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'resources', '')

# Handlers of the open dialog; dropped when it closes.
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
    """Builds the dialog."""
    inputs = args.command.commandInputs
    inputs.addTextBoxCommandInput('text_box', 'Text', 'Some text', 1, False)
    units = app.activeProduct.unitsManager.defaultLengthUnits
    inputs.addValueInput('value_input', 'Distance', units, cw.core.ValueInput.createByString('1'))
    futil.add_handler(args.command.execute, command_execute, local_handlers=local_handlers)
    futil.add_handler(args.command.destroy, command_destroy, local_handlers=local_handlers)


def command_execute(args: cw.core.CommandEventArgs):
    """Shows what was entered."""
    inputs = args.command.commandInputs
    text = inputs.itemById('text_box').text
    distance = inputs.itemById('value_input').expression
    ui.messageBox(f'Text: {text}\nDistance: {distance}')


def command_destroy(_args: cw.core.CommandEventArgs):
    """Drops the dialog's handlers."""
    local_handlers.clear()
