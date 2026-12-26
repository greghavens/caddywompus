// Talks to the add-in that owns this palette.

function sendToAddIn() {
  const text = document.getElementById('text').value;
  const message = { arg1: text, arg2: new Date().toISOString() };
  // The add-in's incomingFromHTML handler receives the data and may answer.
  cw.fusionSendData('messageFromPalette', JSON.stringify(message)).then((answer) => {
    document.getElementById('fromAddIn').textContent = answer;
  });
}

// Called by the add-in through Palette.sendInfoToHTML.
window.fusionJavaScriptHandler = {
  handle: function (action, data) {
    if (action === 'updateMessage') {
      document.getElementById('fromAddIn').textContent = data;
    }
    return 'OK';
  },
};
