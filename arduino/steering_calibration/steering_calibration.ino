// Match this pin to the potentiometer signal wire before uploading.
const int POT = A3;

void setup() {
    Serial.begin(115200);
}

void loop() {
    Serial.println(analogRead(POT));
    delay(200);
}
