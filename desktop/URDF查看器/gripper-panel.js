const inputs = Array.from({length: 6}, (_, index) => {
  const label = document.createElement('label');
  label.textContent = 'J' + (index + 1) + ' ';
  const input = document.createElement('input');
  input.type = 'number';
  input.step = 'any';
  input.value = '0';
  input.style.width = '70px';
  label.append(input);
  document.querySelector('#fkAngles').append(label);
  return input;
});
document.querySelector('#fkCalc').onclick = async () => {
  const output = document.querySelector('#fkResult');
  try {
    const query = new URLSearchParams();
    for (const input of inputs) {
      if (!Number.isFinite(input.valueAsNumber)) throw Error('请填入全部六个角度');
      query.append('deg', input.value);
    }
    const response = await fetch('/api/gripper-position?' + query);
    if (!response.ok) throw Error(await response.text());
    const values = await response.json();
    output.textContent = ['X','Y','Z'].map(axis => axis+' '+values[axis+'_mm'].toFixed(2)+' mm').join(' · ');
  } catch (error) { output.textContent = error.message; }
};
